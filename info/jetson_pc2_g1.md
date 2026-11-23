# Connecting to the G1 Jetson (PC2) Desktop from a Mac

Use this guide to see the desktop of the Jetson inside the Unitree G1 (PC2) on your Mac, without a monitor attached to it.

**Jetson address for SSH:** 192.168.0.102
**Jetson username:** unitree

Note: `hostname -I` also shows 192.168.123.164 and 172.17.0.1. Ignore those for this guide. 192.168.0.102 is the address that works from your Mac.

**Wired connection:** A hardwired Ethernet connection to the Jetson worked through a Mokin multi-port adapter on the G1. Use that wired connection if Wi-Fi is unreliable.

## Before you start

- The G1 and its Jetson (PC2) must be turned on.
- Your Mac must be on the same network as the Jetson (the one at 192.168.0.x).
- Have two passwords ready:
  - **Jetson login password:** the password for the `unitree` account on PC2.
  - **VNC password:** the password you created with `x11vnc -storepasswd`. This is not the Jetson login password.
- Check with the lab before starting anything. PC2 may be running robot control software, and stopping it can affect the robot.
- You need **Terminal** (built in) and **VNC Viewer** on your Mac.

## Part 0: One-time setup on the G1 Jetson

Do this once, from the Jetson's own desktop or over SSH.

1. On the Jetson, install the VNC server and set its password:

   ```
   sudo apt update
   sudo apt install x11vnc
   x11vnc -storepasswd
   ```

2. Enter the VNC password when prompted, and confirm it. Use the password you chose, and keep it somewhere safe.

3. Turn on screen sharing in Ubuntu so the desktop can be viewed remotely:
   - Open **Settings > Sharing** on the Jetson's desktop.
   - Turn on **Screen Sharing**.
   - Turn on the option that requires a password, then set one.

   This is needed before you connect on port 5901. Ubuntu's Screen Sharing uses port 5900 and its own password. The x11vnc server in Part 2 uses port 5901 and the VNC password from step 2. Don't mix them up.

## Part 1: Connect to the Jetson with Terminal

1. On your Mac, press **Command + Space**, type **Terminal**, and press Enter.
2. Copy and paste this command, then press Enter:

   ```
   ssh -L 5901:localhost:5901 unitree@192.168.0.102
   ```

3. The first time, type `yes` if asked to continue connecting.
4. Type the **Jetson login password** and press Enter. Characters won't appear as you type. That's normal.
5. When the prompt looks like `unitree@...$`, you're connected. Leave this window open.

## Part 2: Start the VNC server on the Jetson

6. In the same Terminal window, run:

   ```
   x11vnc -display :1 -auth /run/user/1000/gdm/Xauthority -forever -usepw -rfbport 5901
   ```

7. Wait until it stops printing and shows that it's running. Leave this window open, since closing it stops the server.

This uses display `:1`, which is the logged-in desktop on PC2. Display `:0` is the login screen, so `-auth guess` won't work there.

If it says "Address already in use," the port is taken. Try a different port (for example 5902) in steps 2, 6, and the VNC address below.

If the auth path gives an error, check that the file exists with `ls -l /run/user/1000/gdm/Xauthority`.

## Part 3: Open the Jetson desktop in VNC Viewer

8. Open **VNC Viewer** on your Mac.
9. Go to **VNC Viewer > Preferences** (or **Settings**). Set **Encryption** to **Prefer off**, then close the window.
10. In the address bar, type `localhost::5901` (two colons) and press Enter.
11. Enter the **VNC password** you set in Part 0.
12. The Jetson's desktop should appear.

## When you're finished

13. Close the VNC Viewer window.
14. In the Terminal window running x11vnc, press **Control + C** to stop the server.
15. Type `exit` and press Enter to close the connection.

## Troubleshooting

- **No response or "connection refused":** Make sure the G1 is on, your Mac is on the same network, and x11vnc is running (step 6).
- **Wrong address:** Use 192.168.0.102 for SSH. Don't use 192.168.123.164, which is the robot's internal network.
- **Encryption error in VNC Viewer:** Recheck step 9, and make sure you typed `localhost::5901` with two colons.
- **Password rejected:** Use the VNC password from Part 0, not the Jetson login password. To reset it, run `x11vnc -storepasswd` again, then restart x11vnc.
- **"auth guess: failed":** You're using the wrong display. Use the command in step 6, which points to display `:1`.
- **Slow screen:** This is normal over VNC. NoMachine may be faster. See the Jetson Orin Nano guide for NoMachine setup.

## Notes

- If the Jetson's IP changes, check with `hostname -I` and use the address that works on your home network.
- After a reboot, repeat Parts 1 and 2.
- Unfortunately a HDMI or USB-C based EDID emulator was not able to operate the jetson on board the G1 in headless mode. This means that the monitor needs to be connected to the jetson on port 9 using a usb-c extender