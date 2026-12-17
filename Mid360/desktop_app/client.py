"""Qt-owned WSL process and authenticated loopback telemetry connection."""

import json
from pathlib import Path
import secrets
import shlex
import sys
import time

from PySide6.QtCore import QObject, QProcess, QTimer, Signal
from PySide6.QtNetwork import QAbstractSocket, QTcpSocket


class BackendClient(QObject):
    telemetry = Signal(dict)
    response = Signal(str, bool, object)
    connection = Signal(bool, str)
    log = Signal(str)
    finished = Signal()

    def __init__(self, project, distro="Ubuntu", parent=None):
        super().__init__(parent)
        self.project = Path(project)
        self.distro = distro
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_process)
        self.process.finished.connect(self.process_finished)
        self.process.errorOccurred.connect(lambda error: self.log.emit(self.process.errorString()))
        self.socket = QTcpSocket(self)
        self.socket.connected.connect(self.authenticate)
        self.socket.readyRead.connect(self.read_socket)
        self.socket.disconnected.connect(self.disconnected)
        self.socket.errorOccurred.connect(lambda error: None)
        self.timer = QTimer(self)
        self.timer.setInterval(1500)
        self.timer.timeout.connect(self.tick)
        self.token = secrets.token_urlsafe(32)
        self.port = None
        self.connected = False
        self.closing = False
        self.stdout = ""
        self.buffer = b""
        self.sequence = 0
        self.pending = {}
        self.last_message = 0

    def start(self):
        if self.process.state() != QProcess.ProcessState.NotRunning:
            return
        self.closing = False
        self.port = None
        self.stdout = ""
        self.connection.emit(False, "正在启动 WSL 服务")
        script = self.project / "desktop_app/start_wsl_backend.sh"
        path = str(script).replace("\\", "/")
        if len(path) > 2 and path[1] == ":":
            path = "/mnt/" + path[0].lower() + path[2:]
        command = f"exec bash {shlex.quote(path)} --token {shlex.quote(self.token)}"
        if sys.platform == "win32":
            self.process.start("wsl.exe", ["-d", self.distro, "--", "bash", "-lc", command])
        else:
            self.process.start("bash", ["-lc", command])
        self.timer.start()

    def read_process(self):
        self.stdout += bytes(self.process.readAllStandardOutput()).decode("utf-8", "replace")
        while "\n" in self.stdout:
            line, self.stdout = self.stdout.split("\n", 1)
            if line.startswith("READY "):
                self.port = json.loads(line[6:])["port"]
                self.connect_socket()
            elif line.strip():
                self.log.emit(line)

    def connect_socket(self):
        if self.port and self.socket.state() == QAbstractSocket.SocketState.UnconnectedState:
            self.socket.connectToHost("127.0.0.1", self.port)

    def send(self, value):
        self.socket.write((json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n").encode())

    def authenticate(self):
        self.buffer = b""
        self.send({"type": "authenticate", "token": self.token})

    def read_socket(self):
        self.buffer += bytes(self.socket.readAll())
        if len(self.buffer) > 20 * 1024 * 1024:
            self.socket.abort()
            return
        latest = None
        events = []
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            try:
                message = json.loads(line)
            except (ValueError, UnicodeDecodeError):
                continue
            self.last_message = time.monotonic()
            if message.get("type") == "authenticated":
                self.connected = True
                self.connection.emit(True, "WSL 已连接")
                if self.closing:
                    self.request("shutdown")
            elif message.get("type") == "telemetry":
                latest = message["data"]
                events.extend(latest.get("events", []))
            elif message.get("type") == "response":
                command, _deadline = self.pending.pop(message.get("id"), ("request", 0))
                self.response.emit(command, message["ok"],
                                   message.get("data") if message["ok"] else message.get("error"))
            elif message.get("type") == "error":
                self.log.emit(message.get("error", "服务连接错误"))
        if latest is not None:
            latest["events"] = list(dict.fromkeys(events))
            latest["transport_age_s"] = max(0, time.time() - latest.get("updated_unix", time.time()))
            self.telemetry.emit(latest)

    def request(self, command, payload=None):
        if not self.connected:
            self.response.emit(command, False, "WSL 服务尚未连接")
            return
        self.sequence += 1
        request_id = str(self.sequence)
        timeout = 400 if command in {"stop", "shutdown"} else 240 if command == "start" else 120
        self.pending[request_id] = (command, time.monotonic() + timeout)
        self.send({"id": request_id, "command": command, "payload": payload or {}})

    def disconnected(self):
        self.connected = False
        self.connection.emit(False, "WSL 连接中断，正在重连")
        pending, self.pending = self.pending, {}
        for command, _deadline in pending.values():
            self.response.emit(command, False, "连接中断，请检查任务状态后重试")

    def tick(self):
        now = time.monotonic()
        for request_id, (command, deadline) in list(self.pending.items()):
            if now >= deadline:
                self.pending.pop(request_id)
                self.response.emit(command, False, "操作响应超时，当前任务状态仍由遥测更新")
        if self.connected:
            self.send({"type": "heartbeat"})
            if time.monotonic() - self.last_message > 7:
                self.socket.abort()
        elif self.process.state() != QProcess.ProcessState.NotRunning:
            self.connect_socket()

    def shutdown(self):
        self.closing = True
        if self.connected:
            self.request("shutdown")
        elif self.process.state() == QProcess.ProcessState.NotRunning:
            self.finished.emit()
        else:
            self.connect_socket()
        # A disconnected backend stops owned tasks after its heartbeat deadline.
        QTimer.singleShot(420000, self.force_close)

    def force_close(self):
        if self.closing and self.process.state() != QProcess.ProcessState.NotRunning:
            self.process.kill()

    def process_finished(self, code, status):
        self.connected = False
        self.port = None
        self.timer.stop()
        self.socket.abort()
        self.connection.emit(False, f"WSL 服务已退出，代码 {code}")
        if self.closing:
            self.finished.emit()
