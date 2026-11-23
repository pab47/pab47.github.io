# Connecting to the Jetson Desktop from a Mac

Use this guide to see the Jetson's desktop on your Mac, with no monitor attached to the Jetson.

**Jetson address:** 192.168.1.214
**Jetson username:** jon2


## Before you start

- The Jetson must be turned on.
- Your Mac must be on the same network as the Jetson.
- Have two passwords ready:
  - **Jetson login password:** the password you use to log in to the Jetson itself.
  - **VNC password:** the password you created with `x11vnc -storepasswd`. This is not the Jetson login password.
- You need two apps on your Mac: **Terminal** (built in) and **VNC Viewer** (from RealVNC's website, if not already installed).

## Part 0: Turn on Screen Sharing on the Jetson (one-time setup)

Do this once while a monitor is connected to the Jetson, or from the Jetson's desktop if you can reach it.

1. On the Jetson, open **Settings**.
2. Click **Sharing** in the left sidebar.
3. Turn on **Screen Sharing**.
4. Turn on the option that requires a password, then set one.
5. Close Settings.

This turns on Ubuntu's built-in screen sharing. It's separate from the x11vnc setup in Parts 1 to 3, which uses its own VNC password. If the built-in server is still running, it can block port 5900, which is why this guide uses port 5901 for x11vnc.

**Important:** Screen sharing must be on, and the password option must be set, before you connect on port 5901. Without it, the Jetson won't accept the VNC connection. Use the x11vnc password from `x11vnc -storepasswd` in Part 3, not the Settings > Sharing password.

## Part 1: Connect to the Jetson with Terminal

1. On your Mac, press **Command + Space**, type **Terminal**, and press Enter.
2. Copy and paste this command, then press Enter:

   ```
   ssh -L 5901:localhost:5901 jon2@192.168.1.214
   ```

3. The first time you connect, you may see a question like "Are you sure you want to continue connecting?" Type `yes` and press Enter.
4. When it asks for a password, type the **Jetson login password** and press Enter. The characters won't appear on screen. That's normal.
5. You're connected when the prompt changes to something like `jon2@jon2-desktop:~$`. This window now controls the Jetson. Leave it open.

## Part 2: Start the VNC server on the Jetson

6. In the same Terminal window, copy and paste this command, then press Enter:

   ```
   x11vnc -display :0 -auth guess -forever -usepw -rfbport 5901
   ```

7. It prints a lot of text. That's normal. Wait until it stops and shows that it's running. Leave this window open, because closing it stops the server.

## Part 3: Open the Jetson desktop in VNC Viewer

8. Open **VNC Viewer** on your Mac.
9. Click **VNC Viewer > Preferences** (or **Settings**). Set **Encryption** to **Prefer off**, then close the window.
10. In the address bar at the top, type:

    ```
    localhost::5901
    ```

    Note the two colons. Press Enter.

11. When it asks for a password, type the **VNC password**. This is the password you created with `x11vnc -storepasswd`.
12. The Jetson's desktop should appear in the VNC Viewer window.

## When you're finished

13. Close the VNC Viewer window.
14. Click the Terminal window that's running x11vnc and press **Control + C** to stop the server.
15. Type `exit` and press Enter to close the connection to the Jetson.

## Troubleshooting

- **"Connection refused" or no response:** Make sure the Jetson is on and that x11vnc is running (step 6). Check that the address is 192.168.1.214.
- **Encryption error in VNC Viewer:** Recheck step 9, and make sure you typed `localhost::5901` with two colons.
- **Password rejected:** Use the VNC password from `x11vnc -storepasswd`, not the Jetson login password. If you forgot it, log in over SSH, run `x11vnc -storepasswd` again to set a new one, then restart x11vnc.
- **"Address already in use" on the Jetson:** Another VNC server is using that port. Use a different port number in steps 2, 4, and 6, or stop the other process.

## Notes

- If the Jetson reboots, repeat Part 1 and Part 2.
- If the Jetson's IP address changes, find the new one with `hostname -I` on the Jetson and use it in place of 192.168.1.214.
- You can use a DisplayPort (DP) EDID emulator (dummy plug) on a Jetson to be able to use the desktop on jetson without connecting to a monitor
