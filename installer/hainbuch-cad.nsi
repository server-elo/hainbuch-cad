!include "MUI2.nsh"

Name "Hainbuch CAD 3.0"
OutFile "..\dist\Hainbuch-CAD-Setup.exe"
InstallDir "$PROGRAMFILES64\Hainbuch CAD"
InstallDirRegKey HKLM "Software\Hainbuch CAD" "InstallDir"
RequestExecutionLevel admin
Unicode True

!define MUI_ICON "..\assets\HainbuchCAD.ico"
!define MUI_UNICON "..\assets\HainbuchCAD.ico"
!define MUI_ABORTWARNING
!define MUI_FINISHPAGE_RUN "$INSTDIR\HainbuchCAD.exe"
!define MUI_FINISHPAGE_RUN_TEXT "Hainbuch CAD jetzt starten"

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH

!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES

!insertmacro MUI_LANGUAGE "German"
!insertmacro MUI_LANGUAGE "English"

Section "Hainbuch CAD (Kernprogramm)" SecMain
  SectionIn RO
  SetOutPath "$INSTDIR"
  File /r "..\dist\HainbuchCAD\*.*"

  WriteRegStr HKLM "Software\Hainbuch CAD" "InstallDir" "$INSTDIR"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "DisplayName" "Hainbuch CAD 3.0"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "DisplayIcon" "$INSTDIR\HainbuchCAD.exe"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "Publisher" "Hainbuch"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "DisplayVersion" "3.0.1"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteUninstaller "$INSTDIR\Uninstall.exe"

  CreateDirectory "$SMPROGRAMS\Hainbuch CAD"
  CreateShortcut "$SMPROGRAMS\Hainbuch CAD\Hainbuch CAD.lnk" "$INSTDIR\HainbuchCAD.exe" "" "$INSTDIR\HainbuchCAD.ico" 0
  CreateShortcut "$SMPROGRAMS\Hainbuch CAD\Hainbuch CAD deinstallieren.lnk" "$INSTDIR\Uninstall.exe"
  CreateShortcut "$DESKTOP\Hainbuch CAD.lnk" "$INSTDIR\HainbuchCAD.exe" "" "$INSTDIR\HainbuchCAD.ico" 0
SectionEnd

Section "Uninstall"
  Delete "$DESKTOP\Hainbuch CAD.lnk"
  RMDir /r "$SMPROGRAMS\Hainbuch CAD"
  RMDir /r "$INSTDIR"
  DeleteRegKey HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD"
  DeleteRegKey HKLM "Software\Hainbuch CAD"
SectionEnd
