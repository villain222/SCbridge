SCProfile - portable profile builder for the Steam Controller bridge dongle
===========================================================================

WHAT THIS IS
  A single program that edits the profile inside the dongle's firmware image
  and can copy the result to the dongle. No Python, no drivers, and nothing is
  installed on the computer it runs on.

WHAT IS IN THIS FOLDER
  SCProfile.exe      the tool (Windows build; see "other systems" below)
  INSTALL.txt        this file
  firmware\          base firmware images (bridge_x360.uf2)
  profiles\          your profiles (.json) and the .uf2 files you build

HOW TO USE
  1. Copy this whole folder onto a USB stick, or anywhere you like.
  2. Run SCProfile.
  3. "Base firmware" should already point at firmware\bridge_x360.uf2.
     If it does not, click ... and pick it.
  4. Adjust the profile, then press BUILD & FLASH.
  5. Put the dongle in flash mode: hold LB + RB + "..." (Steam) on the
     controller for three seconds, or hold BOOT and tap RESET. The RPI-RM2
     drive appears and the tool copies the image automatically.
  6. Unplug and replug the dongle to play.

  Built images go into profiles\ next to their .json, so a profile and its
  firmware stay together. Move the folder to another stick and nothing is lost.

WHAT IT DOES NOT DO
  It cannot put the dongle into flash mode by itself. The production firmware
  is an Xbox 360 device with no control channel back to the PC, so the chord
  (or BOOT+RESET) is the trigger. Everything after that is automatic.

OTHER SYSTEMS (macOS / Linux)
  This .exe is a Windows build; there is no cross-compile. On a Mac or Linux
  machine you can either

  a) run it with Python (already installed on macOS and most Linux; Debian and
     Ubuntu need "sudo apt install python3-tk"):

        python3 tools/scprofile_gui.py

     The folder layout is the same: the tool uses profiles\ and firmware\ in
     the project folder.

  b) or build a native single-file program on that machine:

        cd tools
        pwsh ./build-exe.ps1

     PyInstaller has to run on the target OS. It produces dist/SCProfile (a
     .app on macOS) plus a "SCProfile portable" folder laid out like this one.

  Flashing is a plain file copy to the RPI-RM2 drive, which every OS mounts,
  so nothing else changes between systems.

IF WINDOWS WARNS ABOUT THE PROGRAM
  The executable is unsigned. SmartScreen may ask once: More info -> Run
  anyway. The tool is two readable Python files (scprofile.py,
  scprofile_gui.py) if you would rather inspect it than trust it.

TROUBLESHOOTING
  "missing" beside Base firmware
      firmware\bridge_x360.uf2 is absent or the path is wrong. Pick the file
      again with the ... button.
  "OUTDATED"
      The base image uses an older profile layout. Use the current
      bridge_x360.uf2.
  The RPI-RM2 drive does not appear
      Hold BOOT and tap RESET on the board. If the drive is slow to show up,
      unplug the Steam Controller from the dongle first.
