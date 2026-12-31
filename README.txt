TWO-MOTOR CONTROL WITH A TEENSY 4.1
===================================

You type an angle or a speed on the computer, and one or both gearmotors
turn to it, forwards or backwards. Two AS5600 sensors tell the Teensy how
far each motor has really turned.

IN THIS ZIP
  README.txt                                   this file
  circuit.png                                  the full wiring diagram
  two_motor_blheli_s/two_motor_blheli_s.ino    the Arduino sketch

Extract the zip first (Windows: right-click it, Extract All). Do not open
the sketch from inside the zip.

STATUS ON 31 DECEMBER 2026
The sketch has been loaded on a real Teensy 4.1, and it could read both
sensors. It has NOT yet turned real motors through this ESC. The motor
control was tested only against a computer model of the ESC and motors.
Treat the first run as a test: no load, motors clamped, hands clear.


1. SAFETY
---------
These motors can make up to 70 kg.cm at the output shaft. That is enough to
break fingers.

  * To stop: type x and press Enter. Keep the battery plug within reach. It
    is the real emergency stop.
  * A SHAFT CAN TURN BY ITSELF. After an angle move the motor keeps its
    position. If something pushes the shaft more than 20 degrees away, it
    turns back. Type x before you touch a shaft.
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

If the Teensy came with the sketch already loaded, you only need steps 1 to 3
and 5, and then the Serial Monitor.


5. OPEN THE SERIAL MONITOR
--------------------------
  1. Tools > Serial Monitor.
  2. Choose "New Line" and "115200 baud" at the top of it.
  3. Type p and press Enter. You get one status line for each motor, A and B.

Type every command in the message box and press Enter.


6. FIRST-TIME SETUP
-------------------
Do this once, and again if you change motor wires, the ESC or a sensor.

With the BATTERY DISCONNECTED:
  1. Type p. Both lines must say "magnet ok", with a gain well under 120 (45
     to 90 is good). If not, move the magnet and type p again.
  2. If a line says FAULT, type x. It should answer "cleared."
  3. Type z. Turn motor A's own shaft (the one with the magnet) one full turn
     by hand and type p. "motor turns" for A must show about 1.00 or -1.00.
     Do the same for motor B.

Then:
  4. Take the load off BOTH output shafts and clamp the motors down.
  5. Measure the battery and type its voltage, for example: v 24.6
  6. Connect the battery and wait until the ESC stops beeping.
  7. Type e and press Enter. Read the message, then type y (small letter) and
     press Enter. Each motor makes 4 short turns of up to about half a turn.
     Sending any key stops it.
  8. Both motors should answer something like:
        A: ready. Shortest direct turn 158 deg; shorter ones go past and
        come back.
     This is saved, also when the power is off.

First moves, still without a load:
  9. a 360 100      motor A makes one slow turn
 10. b 360 100      motor B makes one slow turn
 11. a 90 100       watch how it goes past and comes back
 12. s 100          both keep turning
 13. x              both stop
Only then fit the load. Start with a light one.


7. EVERY TIME YOU USE IT
------------------------
  1. Plug in the USB cable and open the Serial Monitor.
  2. Type p. Both lines must say "magnet ok" and not FAULT.
  3. Measure the battery and type its voltage, for example: v 24.6
  4. Set both shafts where you want zero to be and type z.
  5. Connect the battery and wait until the ESC stops beeping.
  6. Run your commands.
  7. To finish: type x, wait for "stopped", disconnect the battery, then
     unplug the USB cable.

The Teensy forgets the zero position and everything set with r, q, l and v
when its power goes off. It remembers only what e saved.


8. COMMANDS
-----------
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
  e               first-time setup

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


10. READING THE STATUS LINE
---------------------------
  A: keeping  rpm 0  angle 90.2  motor turns 5.76  volts 0.0  about 0 A
  limit kg.cm 60  hard work 0 of 15 s  magnet ok gain 60

  first word     stopped, starting, speed, moving, stopping, keeping or FAULT
  angle          output shaft, in degrees from zero
  motor turns    turns of the motor itself: 23 for each output turn
  about .. A     calculated motor current
  magnet         ok, weak, strong or none. The gain should be under 120.
  not set up     type e (section 6)


11. IF SOMETHING GOES WRONG
---------------------------
After a FAULT: disconnect the battery, find the cause, fix it, connect the
battery again and type x.

  Nothing happens when I type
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
      Type x, then e. If it fails again, the ESC may not run BLHeli_S.
  turning the wrong way
      Were motor wires changed? Take the load off and type e again.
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
      Turn the shaft to where zero should be and type z.
  Forwards is the wrong way round
      With the battery and USB disconnected, move that sensor's DIR wire
      from GND to 3.3V. Take the load off and type e again.
  Upload fails
      Close other programs that use the port, try another USB cable, and
      press the white button on the Teensy.


12. SETTINGS IN THE SKETCH
--------------------------
The part "Settings you may change" near the top of the sketch holds the pins,
gear ratio and limits. The limits are set for exactly the parts in section 2.
If you use another motor, ESC, battery or fuse, these numbers must be worked
out again.
