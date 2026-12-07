[Setup]
AppName=Aliran
AppVersion=0.1.0
DefaultDirName={commoncf64}\VST3\Aliran.vst3
DisableDirPage=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequired=admin
UninstallFilesDir={commonappdata}\Aliran
OutputDir=output
OutputBaseFilename=Aliran-Setup

[Files]
Source: "build\Aliran_artefacts\Release\VST3\Aliran.vst3\*"; DestDir: "{app}"; Flags: recursesubdirs ignoreversion
