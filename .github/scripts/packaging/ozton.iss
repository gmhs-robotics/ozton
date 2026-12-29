; Compile with Inno Setup 6.3+ via package_desktop.py.
[Setup]
AppId=org.gmhsrobotics.OztonHub
AppName=Ozton Hub
AppPublisher=GMHS Robotics
AppPublisherURL=https://github.com/gmhs-robotics/ozton
AppVersion={#Version}
VersionInfoVersion={#FileVersion}
VersionInfoProductTextVersion={#Version}
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequired=lowest
DefaultDirName={localappdata}\Programs\Ozton Hub
DisableProgramGroupPage=yes
SetupIconFile=ozton.ico
UninstallDisplayIcon={app}\ozton.ico
WizardStyle=modern
Compression=lzma2
SolidCompression=yes
#ifdef Sign
SignTool=ozton
SignedUninstaller=yes
#endif

[InstallDelete]
Type: files; Name: "{app}\bin\ozton-cli.exe"
Type: files; Name: "{app}\bin\ozton-hub.exe"
Type: files; Name: "{app}\bin\ozton-drive-demo.exe"

[Files]
Source: "{#Payload}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "ozton.ico"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{userprograms}\Ozton Hub"; Filename: "{app}\bin\ozton.exe"; WorkingDir: "{app}"; IconFilename: "{app}\ozton.ico"
