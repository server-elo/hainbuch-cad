!include "MUI2.nsh"

!ifndef PRODUCT_VERSION
  !define PRODUCT_VERSION "19.2.1"
!endif

Name "Hainbuch CAD ${PRODUCT_VERSION}"
OutFile "..\dist\Hainbuch-CAD-Setup.exe"
InstallDir "$PROGRAMFILES64\Hainbuch CAD"
RequestExecutionLevel admin
Unicode True

Function .onInit
  SetRegView 64
  ReadRegStr $0 HKLM "Software\Hainbuch CAD" "InstallDir"
  StrCmp $0 "" +2
  StrCpy $INSTDIR $0
FunctionEnd

Function un.onInit
  SetRegView 64
FunctionEnd

!define MUI_ICON "..\assets\HainbuchCAD.ico"
!define MUI_UNICON "..\assets\HainbuchCAD.ico"
!define MUI_ABORTWARNING

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_LICENSE "..\LICENSE-MIT"
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH

!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES

!insertmacro MUI_LANGUAGE "German"
!insertmacro MUI_LANGUAGE "English"

Section "Hainbuch CAD (Kernprogramm)" SecMain
  SectionIn RO
  SetRegView 64
  SetShellVarContext all
  SetOutPath "$INSTDIR"
  File /r "..\dist\HainbuchCAD\*.*"
  File "..\LICENSE-MIT"
  File "..\LICENSE-APACHE"
  File "..\LICENSE-LGPL-2.1"
  File "..\LICENSE-GPL-2.0"
  File "..\THIRD_PARTY_NOTICES.md"

  WriteRegStr HKLM "Software\Hainbuch CAD" "InstallDir" "$INSTDIR"
  WriteRegStr HKLM "Software\Hainbuch CAD" "CompanyName" "Hainbuch CAD"
  WriteRegStr HKLM "Software\Hainbuch CAD" "Version" "${PRODUCT_VERSION}"

  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "DisplayName" "Hainbuch CAD ${PRODUCT_VERSION}"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "DisplayIcon" "$INSTDIR\HainbuchCAD.exe"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "Publisher" "Hainbuch CAD"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "DisplayVersion" "${PRODUCT_VERSION}"
  WriteRegStr HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteUninstaller "$INSTDIR\Uninstall.exe"

  ; Windows file associations (.hcad, .hcpart, .hcasm, .hcdrw, .hcproj)
  WriteRegStr HKLM "Software\Classes\.hcad" "" "HainbuchCAD.Document"
  WriteRegStr HKLM "Software\Classes\.hcpart" "" "HainbuchCAD.Document"
  WriteRegStr HKLM "Software\Classes\.hcasm" "" "HainbuchCAD.Document"
  WriteRegStr HKLM "Software\Classes\.hcdrw" "" "HainbuchCAD.Document"
  WriteRegStr HKLM "Software\Classes\.hcproj" "" "HainbuchCAD.Document"
  WriteRegStr HKLM "Software\Classes\HainbuchCAD.Document" "" "Hainbuch CAD Document"
  WriteRegStr HKLM "Software\Classes\HainbuchCAD.Document\DefaultIcon" "" "$INSTDIR\HainbuchCAD.ico,0"
  WriteRegStr HKLM "Software\Classes\HainbuchCAD.Document\shell\open\command" "" '"$INSTDIR\HainbuchCAD.exe" "%1"'
  System::Call 'shell32::SHChangeNotify(i 0x08000000, i 0, i 0, i 0)'

  CreateDirectory "$SMPROGRAMS\Hainbuch CAD"
  CreateShortcut "$SMPROGRAMS\Hainbuch CAD\Hainbuch CAD.lnk" "$INSTDIR\HainbuchCAD.exe" "" "$INSTDIR\HainbuchCAD.ico" 0
  CreateShortcut "$SMPROGRAMS\Hainbuch CAD\Hainbuch CAD deinstallieren.lnk" "$INSTDIR\Uninstall.exe"
  CreateShortcut "$DESKTOP\Hainbuch CAD.lnk" "$INSTDIR\HainbuchCAD.exe" "" "$INSTDIR\HainbuchCAD.ico" 0
SectionEnd

Section "Uninstall"
  SetRegView 64
  SetShellVarContext all
  Delete "$DESKTOP\Hainbuch CAD.lnk"
  Delete "$SMPROGRAMS\Hainbuch CAD\Hainbuch CAD.lnk"
  Delete "$SMPROGRAMS\Hainbuch CAD\Hainbuch CAD deinstallieren.lnk"
  RMDir "$SMPROGRAMS\Hainbuch CAD"

  ; Safe explicit removal so user files in a shared folder are never wiped
  Delete "$INSTDIR\HainbuchCAD.exe"
  Delete "$INSTDIR\hainbuch-mcp.exe"
  Delete "$INSTDIR\hainbuch-cli.exe"
  Delete "$INSTDIR\hainbuch-web.exe"
  Delete "$INSTDIR\gmsh.exe"
  Delete "$INSTDIR\ccx.exe"
  Delete "$INSTDIR\*.dll"
  Delete "$INSTDIR\HainbuchCAD.ico"
  Delete "$INSTDIR\LICENSE-MIT"
  Delete "$INSTDIR\LICENSE-APACHE"
  Delete "$INSTDIR\LICENSE-LGPL-2.1"
  Delete "$INSTDIR\LICENSE-GPL-2.0"
  Delete "$INSTDIR\THIRD_PARTY_NOTICES.md"
  Delete "$INSTDIR\Uninstall.exe"
  RMDir "$INSTDIR"

  DeleteRegKey HKLM "Software\Classes\.hcad"
  DeleteRegKey HKLM "Software\Classes\.hcpart"
  DeleteRegKey HKLM "Software\Classes\.hcasm"
  DeleteRegKey HKLM "Software\Classes\.hcdrw"
  DeleteRegKey HKLM "Software\Classes\.hcproj"
  DeleteRegKey HKLM "Software\Classes\HainbuchCAD.Document"
  System::Call 'shell32::SHChangeNotify(i 0x08000000, i 0, i 0, i 0)'

  DeleteRegKey HKLM "Software\Microsoft\Windows\CurrentVersion\Uninstall\HainbuchCAD"
  DeleteRegKey HKLM "Software\Hainbuch CAD"
SectionEnd
