[Setup]
AppName=Mbud Space
AppVersion=0.4.0
DefaultDirName={commoncf64}\VST3\Mbud Space.vst3
DisableDirPage=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequired=admin
UninstallFilesDir={commonappdata}\MbudSpace
OutputDir=output
OutputBaseFilename=MbudSpace-Setup

[Files]
Source: "build\MbudSpace_artefacts\Release\VST3\Mbud Space.vst3\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion
