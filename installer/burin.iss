; Inno Setup script for Burin. Build it with installer\build-installer.cmd, which passes RuntimeDir.
; Installs for the current user only: no administrator password needed.

#ifndef RuntimeDir
  #error Run installer\build-installer.cmd: it finds the Visual C++ runtime and passes RuntimeDir
#endif
#define AppVersion "0.1.0"
#define Bin "..\cam\build\Release"

[Setup]
AppId={{6F0B3C52-9A4D-4E1B-8C7E-2D5A41F0B9C3}
AppName=Burin
AppVersion={#AppVersion}
AppVerName=Burin {#AppVersion}
AppPublisher=DeepFriedDepp
AppPublisherURL=https://github.com/DeepFriedDepp/Burin
AppSupportURL=https://github.com/DeepFriedDepp/Burin/issues
AppUpdatesURL=https://github.com/DeepFriedDepp/Burin/releases
VersionInfoVersion={#AppVersion}
DefaultDirName={autopf}\Burin
DisableProgramGroupPage=yes
DisableReadyPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
InfoBeforeFile=before-install.txt
SetupIconFile=..\assets\icon\windows\app_icon.ico
UninstallDisplayIcon={app}\Burin.exe
UninstallDisplayName=Burin
OutputDir=..\dist
OutputBaseFilename=BurinSetup-{#AppVersion}
Compression=lzma2/max
SolidCompression=yes
; file times in UTC: local times would tell the time zone of the PC that built it
TimeStampsInUTC=yes
WizardStyle=modern

[Tasks]
Name: desktopicon; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"

[Files]
Source: "{#Bin}\app\Burin.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Bin}\burin-cli.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Bin}\burin-guard.exe"; DestDir: "{app}"; Flags: ignoreversion
; the Visual C++ runtime, beside the programs, so nothing else has to be installed first
Source: "{#RuntimeDir}\msvcp140.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RuntimeDir}\vcruntime140.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#RuntimeDir}\vcruntime140_1.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\data\tool_library.json"; DestDir: "{app}\data"; Flags: ignoreversion
Source: "..\data\machine_z1.json"; DestDir: "{app}\data"; Flags: ignoreversion
Source: "..\data\samples\*"; DestDir: "{app}\data\samples"; Flags: ignoreversion
Source: "..\jobs\*.json"; DestDir: "{app}\jobs"; Flags: ignoreversion
Source: "..\assets\*"; DestDir: "{app}\assets"; Flags: ignoreversion recursesubdirs
Source: "..\tools\import_makera_library.py"; DestDir: "{app}\tools"; Flags: ignoreversion
Source: "..\docs\*"; DestDir: "{app}\docs"; Flags: ignoreversion recursesubdirs
Source: "..\README.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\LICENSE"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\THIRD_PARTY_NOTICES.md"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\Burin"; Filename: "{app}\Burin.exe"; WorkingDir: "{app}"
Name: "{autodesktop}\Burin"; Filename: "{app}\Burin.exe"; WorkingDir: "{app}"; Tasks: desktopicon

[Run]
Filename: "{app}\Burin.exe"; Description: "{cm:LaunchProgram,Burin}"; WorkingDir: "{app}"; Flags: nowait postinstall skipifsilent
