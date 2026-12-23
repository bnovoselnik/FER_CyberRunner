Hardware Setup
=====

## List of Components

### Tools
* 3D-Printer access and filament. We printed all parts in PETG on a Bambu Lab X2D (the original instructions: PLA, tested with a Bambu X1E)
* Toolkit with Allen wrenches, screwdrivers, and a handheld drill
* Wire cutters and strippers
* Soldering iron
* Heat gun or hair dryer
* Pliers

### Labyrinth
<!-- * 1x [BRIO Labyrinth](https://www.brio.us/en-US/products/games/labyrinth-game-63400000) (wooden version) -->
* 1x <a href="https://www.brio.us/en-US/products/games/labyrinth-game-63400000" target="_blank">BRIO Labyrinth</a> (wooden version)

### XL330-M077-T Motors 
* 2x <a href="https://www.robotis.us/dynamixel-xl330-m077-t/" target="_blank">ROBOTIS Dynamixel XL330-M077-T</a>
* 1x <a href="https://www.robotis.us/u2d2/" target="_blank">ROBOTIS U2D2</a>
* 1x <a href="https://www.robotis.us/u2d2-power-hub-board-set/" target="_blank">ROBOTIS U2D2 Power Hub Board</a>
* 3x wires to extend cable to reach between both motors
* 1x 5V3A Power Supply (2.5mm ID / 5.5mm OD) - <a href="https://www.amazon.com/Supply-Adapter-100-240V-Replacement-Transformer/dp/B0B524GZMN" target="_blank">example</a>
* 2x motor couplings (to 3d print), in one of these versions. V4 and V5 are clamped to the labyrinth shaft with M2 bolts, so they need no heating. Both work; our robot uses V5.
    * <a href="assets/motors/motor_shaft_coupler_V5.step" target="_blank">V5</a>: a slotted sleeve and a separate clamp ring, tightened with 1 bolt
    * <a href="assets/motors/motor_shaft_coupler_V4.step" target="_blank">V4</a>: a body and a separate clamp half, tightened with 2 bolts
    * <a href="assets/motors/motor_shaft_coupler.step" target="_blank">Original</a>: pressed onto the shaft, if necessary with heat. It may break after being coupled to the motor, so we recommend to print 2x extra.
* To clamp the couplings to the labyrinth shafts (not needed for the original):
    * V5: 2x M2x8 bolts (DIN 912) and 2x M2 nuts (DIN 934)
    * V4: 4x M2x10 bolts (DIN 912) and 4x M2 nuts (DIN 934)
* 2x <a href="assets/motors/motor_mounting_bracket_FER.step" target="_blank">Motor mounting brackets with the FER logo</a> (to 3d print), or the <a href="assets/motors/motor_mounting_bracket.step" target="_blank">original brackets</a>
* 8x M2x6 B610 bolts fix couplers to the motors (included with motors)
* 4x threaded wood inserts M4x8 and 4x M4x10 bolts to mount the brackets with the FER logo to the labyrinth (original brackets: 4x M3x10 bolts)
* Heat shrink


### Camera
* 1x TechNexion VCS-AR0234-C USB3 camera. This fork uses it at 1920 × 1200, MJPEG at 60 fps, on a USB 3 port. The original CyberRunner used the <a href="https://www.e-consystems.com/industrial-cameras/ar0234-usb3-global-shutter-camera.asp#" target="_blank">e-con See3CAM_24CUG</a> (with enclosure), which has the same AR0234 sensor.
* 1x <a href="assets/camera/camera_bracket_FER_v2.step" target="_blank">Camera bracket</a> for the TechNexion VCS-AR0234-C (to 3d print). For the See3CAM_24CUG, print the original <a href="assets/camera/camera_mounting_plate.step" target="_blank">camera mounting plate</a> instead.
* 4x M3x8 bolts to attach the camera to the camera bracket (original mounting plate: 4x M2x8)
* 1x 90-degree USB-C male to USB-C female adapter, rated for 10 Gbps, because the USB port is on the top of the camera, inside the bracket. We use <a href="https://www.amazon.de/-/en/dp/B0F9YFLVJN" target="_blank">this one from UGREEN</a>.
* 2x 2020 T-slotted Aluminum with lengths of 40 cm and 20 cm
* 5x L-brackets for T-slotted aluminum, size M5 (original mounting plate: 7x)
* 7x T-slot nuts, size M5 (original mounting plate: 9x)
* 7x T-slot bolts, size M5x8 (original mounting plate: 9x)
* 1x M5 bolt and T-slot nut to attach the camera bracket to the aluminum profile (original mounting plate: 2x T-slot bolts, size M4x10, to attach it to the L-brackets)
* 3x M4 T-nuts for wood (with prongs) and 3x M4x10 bolts to attach the scaffolding to the labyrinth

!!! note "Information"
    One of the ends of the 40 cm T-slotted aluminum parts needs to be tapped for an M5 bolt. 

### Miscellaneous
* 8x <a href="https://www.herma.co.uk/office-home/product/colour-dots-small-pack-1833/" target="_blank">Dark blue circle labels</a> (8mm diameter)
* 1x <a href="https://www.amazon.com/Ravensburger-27468-GraviTrax-Ball-Box/dp/B0BSX781QZ" target="_blank">Blue colored marbles</a>

## Building CyberRunner

###  XL330-M077-T Motors

1. Using a flathead screwdriver, carefully pry the two knobs off of the labyrinth. Applying heat to the knobs with a heat gun or hair dryer will facilitate this process.
![knobs](img/knobs.jpg)
<br><br>

2. Secure the motor couplers to the motors using the provided M2x6 bolts. With V5, attach the slotted sleeve to the motor first and then put the clamp ring on, because the ring partly covers the bolts. The first picture shows the original couplers, the second one the sleeves and clamp rings of V5.
![newcouplers](img/newcouplings.jpg)
![couplerv5](img/coupler_v5_parts.jpg)
<br><br>

3. Prepare the holes for the motor housings (brackets). Mark the two holes of each bracket on the labyrinth's wooden frame, drill them with a 5 mm drill bit and screw in the M4x8 threaded inserts. T-nuts, as used for the camera scaffolding below, are not possible here: the holes are below the labyrinth board, which can't be tilted out of the way. Be careful: the wooden panel is only 8 mm thick, as long as the inserts, so the holes have to go all the way through. (For the original brackets, drill pilot holes for the M3x10 bolts.)
<br><br>

4. Connect the motors to the labyrinth shafts:
    * V5: push the coupler, with the clamp ring on it, onto the shaft. Put the M2 nut into its slot on one side of the ring and tighten the M2x8 bolt from the other side.
    * V4: slide the coupler onto the shaft, put the clamp half on and tighten the two M2x10 bolts evenly.
    * Original: press the coupler onto the shaft. If necessary, slightly heat it with a heat gun or hair dryer to assist with the fitting.

    Slide the 3D-printed housings over the motors and secure them to the inserts in the labyrinth with the M4x10 bolts (original brackets: M3x10 bolts). The first two pictures show the V5 coupler and the bracket with the FER logo, the last one the original version.
![couplerv5mounted](img/coupler_v5_mounted.jpg)
![motorbracketfer](img/motor_bracket_FER.jpg)
![newnuts](img/newhousing.jpg)
<br><br>

<!-- ###  MX-12W Motors (Option 2)

!!! warning "Disclaimer"

    The Dynamixel MX-12W motors have been discontinued. Instructions for the Dynamizel XL330-M077-T motors are above.

1. Carefully remove the two knobs from the labyrinth by using a flathead screwdriver and pressing the knobs away from the labyrinth board. Slightly heating the knobs with a heat gun or a hairdryer will facilitate this process.
![knobs](img/knobs.jpg)
<br><br>

2. Mount the motor couplers to the front of the motors using the M2x6 bolts included with the motors.
![couplers](img/couplers.jpg)
<br><br>

3. Insert the included nuts on the underside of the motors.
![nuts](img/nuts.jpg)
<br><br>

4. Mount the included mounting frames of the motors to the 3d-printed mounting brackets using the included M2x6 bolts and nuts.
![brackets](img/brackets.jpg)
<br><br>

5. Attach the motors to the mounting frames using the included M2x6 bolts.
![motorframe](img/motorframe.jpg)
<br><br>

6. Press both motor couplers over the labyrinth shafts. You may need to slightly heat the couplers with a heat gun or hairdryer. Then, fix the motors to the labyrinth by using the M2.5x10 wood screws.
![motorfix](img/motorfix.jpg) -->


### Camera

The camera has to be have a stable view of the whole labyrinth. This can be done with a scaffolding made with 2020 T-slotted Aluminum and a 3D-printed camera bracket as described below. The pictures of the scaffolding show the original mounting plate and camera.
![cameraparts](img/camera_scaffolding_parts.jpg)


1. Tap one end of the 40 cm T-slotted aluminum to fit a M5 bolt. Mount the camera in the camera bracket with four M3x8 bolts through the holes in its sides. Plug the 90-degree USB-C adapter into the top of the camera, so that the cable leaves through the opening in the side of the bracket. Then attach the bracket to the aluminum profile with one M5 bolt through the slot in its top, into a T-slot nut in the profile. To adjust the camera position in both axes, loosen the bolt and slide the bracket along the profile, or across it along the slot. (With the original mounting plate, use four M2x8 bolts for the camera.) Assemble the aluminum profiles as shown in the picture.  
![cameramount](img/cameramountnew.jpg)
![camerabracketfer](img/camera_bracket_FER.jpg)
![camerausbadapter](img/camera_usb_adapter.jpg)
<br><br>

2. Hold the scaffolding against the outside of the labyrinth's wooden frame and mark the holes of the three lower L-brackets: one on each side of the profile and one below it. Ensure that the profile is centered with respect to the playing area. Note that the shaft for the knob on the opposite end is not centered with respect to the playing area. Drill the three holes through the frame with a 5 mm drill bit, and press or hammer the T-nuts in from the inside of the frame. They must not touch the moving parts of the labyrinth.
<br><br>

3. Bolt the three L-brackets to the T-nuts from the outside with M4x10 bolts. The picture shows the L-brackets from the outside, the two upper T-nuts from the inside, and the lower T-nut from below.
![cameratnuts](img/camera_scaffolding_tnuts.jpg)
<br><br>

4. Adjust the height of the camera so the distance between the bottom of the lens and the labyrinth playing area is approximately 25cm. The picture is from the original instructions.
![camerafix](img/camerafixnew.jpg) 

!!! note "Original mounting"
    The original instructions attach the scaffolding with a 3D-printed <a href="assets/camera/camera_assembly_mount.step" target="_blank">camera assembly bracket</a>, which is fixed to the labyrinth with four M2.5x10 bolts; the L-brackets are bolted to it with three M3x8 bolts and M3 washers. We use T-nuts instead, because machine bolts don't hold well directly in wood.

    ![camerabracket](img/camera_bracket.jpg)

<!-- !!! Warning

    Ensure that the wood screws do not interfere with the motion of the labyrinth playing surface!(TODO photo - also update photo with correct side of labyrinth) -->

### Calibration Markers

Next, blue markers are placed on the labyrinth to estimate the inclination angles of the labyrinth playing surface.

1. Place the first four blue labels on the center of each corners of the inner labyrinth playing surface. The labels should align with the outer edges since the diameter of the labels and the width of the edge are both 8mm. 
<br><br>
2. Place the next four blue labels on the outer perimeter of the labyrinth. The centers of each label should be 5cm from the inner edge of the external enclosure of the game along the short sides of the labyrinth, as shown in the image below.
<br><br>
![markers](img/markers.jpg)

### Cabling

![allcables](img/all_cabling.jpg)


1. Clip the ends of two ROBOT X3P cables. Add extra wire between the corresponding pins and solder the connections. Cover the connections with heat shrink.
![extendedcable](img/extended_cable.jpg)
<br><br>

2. Use the extended ROBOT X3P cable to connect the motors together. Connect the motor opposite the camera scaffolding to the U2D2 with the ROBOT X3P cable from the Starter Kit. Connect the U2D2 to the Power Hub with another ROBOT X3P cable. See the <a href="https://emanual.robotis.com/docs/en/parts/interface/u2d2_power_hub/" target="_blank">U2D2 Power Hub Manual</a> for more information.


3. The U2D2 communicates the computed actions from the computer to the motors. Connect it to the computer with the USB Micro-B cable provided in the Starter Kit.


4. Connect the camera to a USB 3 port of the computer with the included USB cable, through the 90-degree adapter if you use the camera bracket for the TechNexion camera.


5. Plug in the 5V Power Supply and connect it to the U2D2 Power Hub to power the motors.

!!! warning "Warning"

    The power supply in the Starter Kit is 12 V and should not be used with these motors!


6. OPTIONAL: Use the included rivets and supports to secure the U2D2 and Power Hub to the side or bottom of the labyrinth. If desired, organize the cables with zip ties and zip tie mounts. 
<!-- (TODO photo) -->
