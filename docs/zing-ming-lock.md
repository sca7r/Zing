# Zing-Ming lock (squeeze bayonet)

Zing's arm tips carry the tongue, and Ming's arm tips carry the socket. The bodies are identical, and both robots come from `zing_design.FCMacro` (`ROBOT = "zing"` or `"ming"`).

- Tongue: a 6 mm 6061 flat bar (Z ±10) held in the beam tip by 2× M3, with a Ø4 steel dowel pressed through it near the tip that sticks out 4 mm (outboard).
- Socket (PETG, on Ming): a 6 mm lip with a cavity behind it. The mouth is 12.6 mm wide and has a 3 mm chamfer (±3 mm capture).
- Dock: both arms at q=0 and hips 2*lock_j = 712 mm apart. Zing's pads sit at lock_w=60 and Ming's at 66. The robots drive together, then Ming squeezes to 60, which slides the socket 6 mm and hooks the pin 3.7 mm behind the lip.
- The left and right joints mirror each other, so a locked Ming can't move sideways. Unlocking takes only Ming's squeeze (to 66), after which the robots drive apart. No motors are added: each robot still has 5.
- The macro report checks this under "dock": insert path, lock slide, pull-apart blocked and over-slide blocked.
- Open items: load-test a printed socket (bending goes through the PETG walls). Set park_arm per robot (Zing 29.3°, Ming 20.8°); the Params sheet currently shares one value. Both robots are over the 4.4 kg budget (Zing about 4.45 kg, Ming about 4.43 kg).
- All Params live in zing.FCStd/ming.FCStd. The macro's OUT path is the Windows folder D:\Projects\zing; change it when running FreeCAD on Linux.
