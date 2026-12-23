#define AppName "MID360 定位工作台"
#ifndef AppVersion
  #define AppVersion "0.1.0-preview.2"
#endif
#define AppPublisher "JNUSSR"
#define AppExeName "MID360Desktop.exe"
#define AppSourceDir AddBackslash(SourcePath) + "..\dist\MID360Desktop"
#define AppOutputDir AddBackslash(SourcePath) + "output"
#define AppOutputName "MID360Desktop-" + AppVersion + "-win-x64-setup"

[Setup]
AppId={{8C2C331B-236C-4BC0-9A4C-3E24F30F4CD0}
AppName={#AppName}
AppVersion={#AppVersion}
AppPublisher={#AppPublisher}
DefaultDirName={localappdata}\MID360Desktop
DisableDirPage=yes
DisableWelcomePage=no
UsePreviousAppDir=no
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
WizardStyle=modern
OutputDir={#AppOutputDir}
OutputBaseFilename={#AppOutputName}
Compression=lzma2/ultra64
SolidCompression=yes
UninstallDisplayName={#AppName} {#AppVersion}
CloseApplications=yes
RestartApplications=no
SetupLogging=yes
Uninstallable=yes

[Languages]
Name: "chinesesimplified"; MessagesFile: "compiler:Languages\ChineseSimplified.isl"

[Files]
Source: "{#AppSourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{autoprograms}\MID360 定位工作台"; Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"
Name: "{autodesktop}\MID360 定位工作台"; Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"; Tasks: desktopicon

[Tasks]
Name: "desktopicon"; Description: "创建桌面快捷方式"; GroupDescription: "快捷方式："; Flags: unchecked

[Run]
Filename: "{app}\{#AppExeName}"; Description: "启动 MID360 定位工作台"; Flags: nowait postinstall skipifsilent unchecked

[Registry]
Root: HKCU; Subkey: "Software\MID360Desktop"; ValueType: string; ValueName: "ProjectRoot"; ValueData: "{code:GetMid360Root}"; Flags: uninsdeletevalue

[Code]
var
  ProjectPage: TInputDirWizardPage;

function GetMid360Root(Param: string): string;
var
  SelectedRoot: string;
begin
  SelectedRoot := RemoveBackslashUnlessRoot(Trim(ProjectPage.Values[0]));
  if FileExists(SelectedRoot + '\scripts\algorithm_catalog.py') then
    Result := SelectedRoot
  else
    Result := SelectedRoot + '\Mid360';
end;

function GetInstallDirectory(Param: string): string;
begin
  Result := AddBackslash(GetMid360Root('')) + 'desktop_app\dist\MID360Desktop';
end;

procedure InitializeWizard();
var
  PreviousRoot, ProjectRootArgument: string;
begin
  ProjectPage := CreateInputDirPage(
    wpWelcome,
    '选择项目仓库',
    '将应用安装到此电脑上的 MID360 项目中。',
    '请选择包含 Mid360 文件夹的仓库目录，或直接选择 Mid360 文件夹。' + #13#10 +
      '安装后快捷方式会直接调用该仓库中的 ROS 脚本。' + #13#10 +
      '运行需要预先配置好的 WSL 2 Ubuntu / ROS 2 Humble 环境。此安装程序仅安装桌面端。',
    False,
    ''
  );
  ProjectPage.Add('');

  if RegQueryStringValue(HKCU, 'Software\MID360Desktop', 'ProjectRoot', PreviousRoot) then
    ProjectPage.Values[0] := PreviousRoot
  else
    ProjectPage.Values[0] := ExpandConstant('{userdocs}\GitHub\2027_Host_Computer');

  ProjectRootArgument := ExpandConstant('{param:MID360PROJECTROOT|}');
  if ProjectRootArgument <> '' then
    ProjectPage.Values[0] := ProjectRootArgument;
  WizardForm.DirEdit.Text := GetInstallDirectory('');
end;

function NextButtonClick(CurPageID: Integer): Boolean;
var
  SelectedRoot: string;
begin
  Result := True;
  if CurPageID <> ProjectPage.ID then
    Exit;

  SelectedRoot := GetMid360Root('');
  if not FileExists(SelectedRoot + '\scripts\algorithm_catalog.py') then
  begin
    MsgBox(
      '所选目录中没有找到 scripts\algorithm_catalog.py。请选择已下载或克隆的 MID360 仓库，版本需与此安装程序匹配。',
      mbError,
      MB_OK
    );
    Result := False;
  end
  else
    WizardForm.DirEdit.Text := GetInstallDirectory('');
end;

function ShouldSkipPage(PageID: Integer): Boolean;
begin
  Result := False;
  if PageID = ProjectPage.ID then
    Result := ExpandConstant('{param:MID360PROJECTROOT|}') <> '';
end;

function PrepareToInstall(var NeedsRestart: Boolean): string;
begin
  Result := '';
  if not FileExists(GetMid360Root('') + '\scripts\algorithm_catalog.py') then
    Result := '请选择已存在的 MID360 仓库。静默安装时使用 /MID360PROJECTROOT="仓库路径"。'
  else if CompareText(RemoveBackslashUnlessRoot(ExpandConstant('{app}')),
                     RemoveBackslashUnlessRoot(GetInstallDirectory(''))) <> 0 then
    Result := '安装目录与所选仓库不一致，请重新运行安装程序并选择项目仓库。';
end;
