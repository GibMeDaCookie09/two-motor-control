TWO-MOTOR CONTROL WITH A TEENSY 4.1
===================================

You choose an angle or a speed on the computer, and one or both gearmotors
turn to it, forwards or backwards. Two AS5600 sensors tell the Teensy how
far each motor has really turned.

There are two ways to control it: the control panel, which opens in the
browser and has buttons for everything, or typed commands.

IN THIS ZIP
  README.txt                                   this file
  control_panel.html                           the control panel
  circuit.png                                  the full wiring diagram
  two_motor_blheli_s/two_motor_blheli_s.ino    the Arduino sketch

Extract the zip first (Windows: right-click it, Extract All). Do not open
the sketch from inside the zip.

STATUS ON 31 DECEMBER 2026
The first version of the sketch was loaded on a real Teensy 4.1 and could
read both sensors. This is version 2. Neither version has turned real motors
through this ESC yet. The sketch and the control panel were tested only
against a computer model of the Teensy's program, the ESC and the motors.
Treat the first run as a test: no load, motors clamped, hands clear.


1. SAFETY
---------
These motors can make up to 70 kg.cm at the output shaft. That is enough to
break fingers.

  * To stop: press STOP or the Esc key in the control panel, or type x and
    press Enter in the Serial Monitor. Keep the battery plug within reach. It
    is the real emergency stop.
  * A SHAFT CAN TURN BY ITSELF. After an angle move the motor keeps its
    position. If something pushes the shaft more than 20 degrees away, it
    turns back. Press STOP (or type x) before you touch a shaft.
  * SHORT ANGLES SWING WIDE. For a turn of less than about 160 degrees, such
    as 90, the shaft goes about 160 degrees PAST the target and then comes
    back. Keep that whole space clear.
  * It does not hold a load when it stands still. Only friction holds it, so
    never use it alone to hold up something that can fall.
  * There is no temperature sensor. Feel for heat after each heavy run, with
    the battery disconnected.
  * Disconnect the battery AND the USB cable before you change any wire.
  * Always fit the 30 A fuse in the battery + wire.


2. PARTS
--------
  1  Teensy 4.1 (an Arduino Uno or Nano will not work)
  1  ReadytoSky 60A BLHeli_S 4-in-1 ESC, 3-6S
  2  Ingenium S38 P223 gearmotors, 23:1, with a 1200 KV brushless motor
  2  AS5600 sensor boards
  2  round magnets with north and south on opposite SIDES of the disc
     ("diametrically magnetised"). A magnet with its poles on the two flat
     faces does not work.
  1  6S lithium battery that can give 30 A. Do not use a bench supply:
     slowing down sends current back into it.
  1  30 A fuse
  1  USB data cable (some cables only charge)

Do not use this sketch with a one-way car or boat ESC. It uses a different
kind of signal.


3. WIRING (see circuit.png)
---------------------------
  Battery +         -> 30 A fuse -> ESC + pad          12 AWG
  Battery -         -> ESC - pad                       12 AWG
  Capacitor that comes with the ESC -> ESC + and - pads, striped side to -

  ESC M1, 3 pads    -> motor A, 3 wires, any order     14 AWG
  ESC M2, 3 pads    -> motor B, 3 wires, any order     14 AWG

  ESC S1            -> Teensy 2
  ESC S2            -> Teensy 3
  ESC GND           -> Teensy GND
  ESC BAT           -> NOTHING. Insulate it. It carries the full battery
                       voltage and would destroy the Teensy.
  ESC S3 S4 CUR TLM -> nothing

  Sensor A:  VCC -> 3.3V   GND and DIR -> GND   SDA -> 18   SCL -> 19
  Sensor B:  VCC -> 3.3V   GND and DIR -> GND   SDA -> 17   SCL -> 16

  * The order of the ESC's pins differs between versions. Go by the names
    printed on the board, not by wire colours. Find the BAT wire with a
    multimeter BEFORE you connect the cable to the Teensy.
  * The sensors get 3.3V, never 5V.
  * Check + and - twice. A reversed battery destroys the ESC.
  * Magnets: fix each one to the end of the MOTOR shaft (the fast one, before
    the gearbox), centred over the sensor chip, with a gap of 1 to 2 mm.


4. PUT THE SKETCH ON THE TEENSY
-------------------------------
Keep the battery disconnected for this whole section.

  1. Install Arduino IDE 2 from https://www.arduino.cc/en/software
     Use the normal installer, not the Microsoft Store version.
  2. In the IDE open File > Preferences (Mac: Arduino IDE > Settings). In
     "Additional boards manager URLs" paste this and click OK:
        https://www.pjrc.com/teensy/package_teensy_index.json
  3. Open Tools > Board > Boards Manager, search for "teensy" and click
     Install. No other libraries are needed.
     (Linux only: also install the rules file from
     https://www.pjrc.com/teensy/00-teensy.rules)
  4. Open two_motor_blheli_s.ino from the extracted folder. Keep it in its
     folder, and keep the folder's name.
  5. Plug in the Teensy. Choose Tools > Board > Teensy > Teensy 4.1, then
     choose the Teensy under Tools > Port.
  6. Click Upload (the arrow). A small Teensy Loader window opens by itself.
     If it asks you to, press the white button on the Teensy once.

If the Teensy already has version 2 of the sketch, skip this section. The
control panel tells you if it finds the older version.


5. OPEN THE CONTROL PANEL
-------------------------
You need Chrome or Edge on a computer. Nothing has to be installed and it
works without internet.

  1. Plug in the Teensy and close the Arduino Serial Monitor. Only one program
     at a time can use the Teensy.
  2. Double-click control_panel.html. If it opens in another browser,
     right-click it, choose Open with, and pick Chrome or Edge.
  3. Click Connect, choose the Teensy in the list and click Connect there.

The top shows both motors: position, speed, magnet and any fault. Below it you
choose the motor, what it should do, the speed and the torque. The text on the
right says in words what will happen before you press the button. If the
button is grey, the red line under it says why.

  STOP or Esc         stops both motors
  Stop A, Stop B      stops one motor
  Let go              the motor stops keeping its position
  Set zero            makes the present position zero
  Clear fault         after a fault, once the cause is fixed
  First-time setup    see section 6
  Save last recording saves the last move as a table for a spreadsheet

Closing the page or unplugging the USB cable stops both motors.


6. FIRST-TIME SETUP
-------------------
Do this once, and again if you change motor wires, the ESC or a sensor.

With the BATTERY DISCONNECTED:
  1. Look at Magnet for each motor. It must say "ok", with a gain well under
     120 (45 to 90 is good). If not, move the magnet.
  2. If a motor shows Fault, click Clear fault. Then click Set zero.
  3. Click First-time setup. Turn motor A's own shaft (the one with the
     magnet) one full turn by hand. It must count about 1.00 or -1.00. Do the
     same for motor B, then click Close.

Then:
  4. Take the load off BOTH output shafts and clamp the motors down.
  5. Measure the battery and enter its voltage under Settings.
  6. Connect the battery and wait until the ESC stops beeping.
  7. Click First-time setup again, tick both boxes and click Start the setup.
     Each motor makes 4 short turns of up to about half a turn. STOP or Esc
     ends it for both motors.
  8. It should end with "Motor A is set up. Motor B is set up." This is saved,
     also when the power is off.

First moves, still without a load:
  9. Motor A, turn by 360 degrees at 100 RPM. Then the same with motor B.
 10. Motor A, turn by 90 degrees. Watch how it goes past and comes back.
 11. Both, keep turning at 100 RPM. Then press STOP.
 12. Both, keep turning at 100 RPM again. Close the page: both must stop.
Only then fit the load. Start with a light one.


7. EVERY TIME YOU USE IT
------------------------
  1. Plug in the USB cable, open the control panel and click Connect.
  2. Both magnets must say "ok", and neither motor may show Fault.
  3. Measure the battery and enter its voltage under Settings.
  4. Set both shafts where you want zero to be and click Set zero on each.
  5. Connect the battery and wait until the ESC stops beeping.
  6. Move the motors.
  7. To finish: press STOP, wait until both say Stopped, disconnect the
     battery, then unplug the USB cable.

The Teensy forgets the zero position, the battery voltage and the other
settings when its power goes off. It remembers only the first-time setup.


8. TYPED COMMANDS
-----------------
You can type these in the box under Messages in the control panel, or in the
Arduino Serial Monitor: Tools > Serial Monitor, with "New Line" and "115200
baud" chosen at the top. Closing the Serial Monitor also stops both motors.

Without a letter in front, a command is for both motors. Put a or b in front
for only one of them.

  90              both turn 90 degrees forwards
  -90             both turn 90 degrees backwards
  a 90            only motor A
  b -90           only motor B
  a 90 b -45      A forwards and B backwards at the same time
  90 50           turn 90 degrees with about 50 kg.cm
  90 300          turn 90 degrees at up to 300 RPM
  90 300 50       turn 90 degrees at up to 300 RPM with about 50 kg.cm

  g 90            go to 90 degrees, counted from zero
  g 0             go back to zero

  s 250           keep turning forwards at 250 RPM
  s -250          keep turning backwards at 250 RPM
  s 250 50        the same with about 50 kg.cm
                  While it runs, s 150 changes the speed. To change the
                  direction, type x first.

  x               stop, let go of the position, clear a fault
  z               make the present position zero
  p               show the status

  r 200           speed for angle moves, 60 to 400 RPM
  q 50            torque, 10 to 70 kg.cm
  l 20            time allowed for hard work, 5 to 60 seconds
  v 24.6          battery voltage, 19 to 25.5
  d               print a recording of the last move (up to 16 s per motor)
  e               first-time setup. In the Serial Monitor it asks you to
                  send y (small letter). Any key stops it.

Good to know:
  * Angles can be from -3600 to 3600 and are counted at the output shaft.
  * After an angle, a second number from 10 to 70 means torque, and a larger
    one means speed. For 60 to 70 RPM type all three numbers: 90 60 40
  * A speed or torque typed with an angle is also used for the next moves.
  * At power-up: 400 RPM, 60 kg.cm, 15 seconds of hard work.
  * The torque is calculated, not measured, so take it as approximate.


9. LIMITS THAT WORK BY THEMSELVES
---------------------------------
  Battery     Both motors together are kept to about 25 A, so the sketch may
              lower the speed. It then says "limited to ... RPM". For
              example, both at 60 kg.cm run at about 290 RPM.
  Hard work   Above roughly 20 kg.cm the time is limited: 30 s up to
              40 kg.cm, 15 s up to 60 and 10 s up to 70. After that the
              motor must rest for about a minute. Changing the torque sets
              this time again, so type l after q.
  Position    If the shaft is pushed more than 20 degrees away it goes back,
              and lets go after 3 failed tries.
  Faults      A jam, a loose magnet, a lost sensor, a wrong direction or too
              high a speed stops the motor. The other motor stops too.


10. READING THE STATUS LINE (typed command p)
---------------------------------------------
  A: keeping  rpm 0  angle 90.2  motor turns 5.76  volts 0.0  about 0 A
  limit kg.cm 60  hard work 0 of 15 s  magnet ok gain 60

  first word     stopped, starting, speed, moving, stopping, keeping or FAULT
  angle          output shaft, in degrees from zero
  motor turns    turns of the motor itself: 23 for each output turn
  about .. A     calculated motor current
  magnet         ok, weak, strong or none. The gain should be under 120.
  not set up     do the first-time setup (section 6)


11. IF SOMETHING GOES WRONG
---------------------------
After a FAULT: disconnect the battery, find the cause, fix it, connect the
battery again and click Clear fault, or type x.

  The panel says it could not open the Teensy
      Close the Arduino Serial Monitor and any other open control panel.
  The Teensy is not in the list
      Try another USB cable (some only charge) and another USB port.
  Connected, but no answer
      This sketch is not on the Teensy. Do section 4.
  Nothing happens when I type in the Serial Monitor
      Choose "New Line" in the Serial Monitor, and check Tools > Port.
  sensor NOT ANSWERING
      A sensor wire is loose or swapped. Check 3.3V, GND, SDA and SCL.
  sensor not found, or no magnet / magnet none
      The magnet is missing or too far away. Type p to see which it is.
  magnet signal too weak
      Move the magnet closer and centre it. The gap must be 1 to 2 mm.
  no full motor turn seen
      The shaft is jammed, or the magnet is loose or off-centre.
  did not start / no turn seen
      The battery is off, the fuse has blown, the ESC is still beeping, a
      motor wire is loose, or the shaft is stuck.
  not set up yet
      Do section 6.
  the ESC did not accept two-way mode / is not in two-way mode
      Clear the fault and do section 6. If it fails again, the ESC may not
      run BLHeli_S.
  turning the wrong way
      Were motor wires changed? Take the load off and do section 6 again.
  cannot reach the speed
      The load is too heavy, the battery is low, or the ESC's startup power
      is too low. In the computer model some moves at 60 to 70 kg.cm failed
      at the usual 0.50 and none at 1.00. It is changed in the ESC's own
      settings program (BLHeliSuite), not in this sketch.
  still turning 5 s after stopping
      The load is pulling the shaft round.
  resting after hard work / BURST LIMIT
      Wait for the time it shows. Check that the motor and ESC are not hot.
  cleared. The angle was lost
      Turn the shaft to where zero should be and click Set zero (or type z).
  Forwards is the wrong way round
      With the battery and USB disconnected, move that sensor's DIR wire
      from GND to 3.3V. Take the load off and do section 6 again.
  Upload fails
      Close the control panel and the Serial Monitor, try another USB cable,
      and press the white button on the Teensy.


12. SETTINGS IN THE SKETCH
--------------------------
The part "Settings you may change" near the top of the sketch holds the pins,
gear ratio and limits. The limits are set for exactly the parts in section 2.
If you use another motor, ESC, battery or fuse, these numbers must be worked
out again.
