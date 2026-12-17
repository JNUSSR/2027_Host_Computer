"""Build the existing command-line invocations for desktop tasks."""


def pipeline_command(script, task):
    kind = task.get("pipeline_kind", task["kind"])
    if kind == "pcd_map":
        command = [script, "localize", "--config", task["config_path"],
                   "--log-root", task["log_directory"]]
        if not task.get("driver", True):
            command.append("--no-driver")
        return command

    command = [script, "live", "--algorithm", task["algorithm"], "--desktop-cloud"]
    if not task.get("driver", True) or task["kind"] == "replay":
        command.append("--no-driver")
    if kind == "fixed_map":
        command.extend(["--fixed-map", task["fixed_map"]])
    if task.get("params_path"):
        command.extend(["--params-file", task["params_path"]])
    command.extend(["--log-root", task["log_directory"]])
    return command


def bag_player_command(bag_path, playback_rate):
    return ["ros2", "bag", "play", "--start-paused", "--rate",
            str(float(playback_rate)), bag_path]


def raw_record_command(script, output_path):
    return [script, "record-raw", output_path]
