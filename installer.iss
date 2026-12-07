[Setup]
AppName=Mbud Space
AppVersion=0.2.0
DefaultDirName={commoncf64}\VST3\Mbud Space.vst3
DisableDirPage=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequired=admin
UninstallFilesDir={commonappdata}\MbudSpace
OutputDir=output
OutputBaseFilename=MbudSpace-Setup

[Files]
Source: "build\installer\plugin\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion
