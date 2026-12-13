# VERSION 1.7.6 (12/13/2026)
    -Changed some driver 2 controls as requested
    -Added some prototype proportionally tuned auto movement to hopefully increase speed and accuracy of movement/rotation
    -Also forgot to mention, but in the last verison (v1.7.5), I removed pollen/nectar max power modes
        -This version, I actually remembered to remove ALL the code relating to it
    -Organization and refactoring, nothing special
    -Path testing teleop modified to test new PID "tuned" auto movement/rotation methods
    -Pollen/Nectar will have 2 different AprilTag alignment targets because the shooters are different
        -No, I didn't actually fix alignment (yet)
        -Well, I did change some things, so it might work? But I HIGHLY doubt it
        -This involved adding AlignmentTarget enum
    -Changed AprilTagStatus enum to be more understandable (the terms used were previously confusing)
    -This version is not at all tested, or even pushed to bot, will likely not be pushed/tested/needed until much later

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.7.5 (12/12/2026)
    -Auto tested, and resulting issues fixed
    -Removed distance sensor and its properties, it's causing more issues that its helping
    -Added (uncommented/updated) nectar shooting code as we finally got a nectar shooter!
        -This also required changing PID tuning OpModes to I can tune the nectar PID
    -Fixed an issue with gradle or something
    -Added intake servo to code (servo to help nectar reach the higher level)
    -Comp day push! (the push was actually after the comp lol)

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.7.4 (12/10/2026)
    -Temporarily excluded back right wheel from average rotations calculation because the encoder isn't working
        -Average will just take the 3 wheels that work, this will be removed when I get the encoder working again
    -Reverted change from v1.7.3 (Max power intake can now be used even if normal intaking is turned off)
        -Was causing more problems than it was solving

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.7.3 (12/10/2026)
    -For some reason the drive wheel were going backwards????? I have no idea, but its fixed :)
    -Fixed movement and rotation in Auto
    -Counts per revolution was wrong because gear ratio was wrong. Now fixed, goes correct distance
    -Field centric drive no longer defaults to on
    -Ensured Auto pathing would work provided move and rotate methods go the correct distance/degrees
    -Fixed changelog spacing. Wow, I really suck at getting it right the first time!
    -Servo raises between every shot, slowing our throughput but increasing consistency. A worthy sacrifice
    -Max power intake can now be used even if normal intaking is turned off
    -If balls stored is 4, and we press intake again, it will not stop intaking
        -This is because something clearly went wrong for us to be intaking again, thus don't get in the way of that

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.7.2 (12/08/2026)
    -Theoretically fixed Auto movement and rotation, but not tested (meaning it won't work)
    -Changed movement in Auto to use units of tiles instead of feet (for simplicity)
    -Rotate in Auto now merges direction with degrees ("-90" instead of "-1, 90")
    -Adjusted Auto pathing accordingly (will be correct provided these methods work correctly)
    -Verified and modifed OpModeUtils such that drive distance returns correct values (provided everything works mechanically)
    -Lots of "provided everything works mechanically" huh? This is annoying
    -Also wow, I am really taking to heart the idea of making many smaller updates huh?
    -Not gonna add a Currently Problematic, it's all the same
        -Unless the code updates fixed them, but I have no way of knowing that at this time

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.7.1 (12/08/2026)
    -SecondTipAuto will now bail and go park if it doesn't detect an AprilTag in 25 seconds
    -Auto pathing slightly fixed, but large part of errors were probably mechanical not code
    -Slightly changed controls
    -Added max power intake, for if ever we feel the need
    -If ejecting, and the distance sensor is tripped, it will now remove 1 from ball count instead of adding
        -Fixing some errors that occasionally happen with intake stopping when trying to eject
    -I've decided I should probably do multiple smaller updates instead of a few large ones

    -Currently problematic:
        -AprilTag alignment
        -Auto movement needs testing and fixing (maybe, to be seen from testing)
        -Driving (definitely mechanical, hard to tell if ONLY mechanical)

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.7.0 (12/06/2026)
    -Fixed an oversight in auto
    -Fixed error spiking returning true several times per spike
    -Removed auto-eject to reduce impact of errors
    -Modified drive controls as requested by driver
    -Now using encoder drive for auto, as opposed to drive by time
        -required some changes to First and Second tip auto's pathing
        -drastically improves Auto pathing consistence and ease of coding new Autos
    -Removed un-needed telemetry system
    -Updated telemetry output (specifically AprilTag related information)
    -Added AprilTagStatus enum for ease's sake
    -AprilTag alignment has been improved but still not working so well
        -Not a big enough issue at the moment to be worth spending a lot of time on

    -Currently problematic: (to be addressed in a future update)
        -AprilTag alignment
        -Auto movement
        -Driving (might be mechanical)

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.6.0 (11/29/2026)
    -Fixed changelog for a previous version
    -Having 4 balls will automatically turn off intake, but not prevent re-enabling it
        -This is to reduce impact of code-malfunctions and to make the system less restrictive and more assistive
    -Fixed the delay for auto turning off/ejecting intake
    -Added a delay to being able to turn it back on to prevent enabling intake when driver attempts to stop it (out of habit)
    -Added dual-driver OpMode, to test having 2 active drivers
        -It has been determined that dual driver is better, and thus the testing OpMode has replaced the normal one

    -Improved AprilTag alignment by involving the IMU because Webcam doesn't detect AprilTags frequently enough to align well
        -Instead, it updates IMU target yaw every detection, and uses IMU heading to align
        -This allows it to align even while it can't see the tag, just as long as it's seen once
    -Note: currently the port to Main TeleOp is not working, will be fixed in the next update

    -Created shooting testing OpMode to test shooting consistency and provide shooting-specific info for testing and analyzing purposes
    -PIDController class now has more getters to access more information about the PID
    -Added a motor power increase to PIDController when battery voltage is low (kicks in when below 12 volts)
    -Improved accuracy of PID error spike detection, and implemented it to detect number of balls shot
        -This is an attempt to maintain a more accurate count of balls, but is slightly more prone to error
    -Automatically drops servo when shooter is stable to optimize shooting time

    -Removed "Risky/Safe" FirstTipAuto to make one normal FirstTipAuto
        -Previously, risky/safe distinction was because auto consistency was lacking
        -Now auto is very good, and doesn't need that distinction. Thus is has been removed in favor of one single FirstTipAuto
    -Added more methods to GenericAuto to allow more modular code and less repetition
    -GenericAuto now uses IMU yaw to rotate instead of...time (which didn't work very well, shocker, I know)
    -Added PathTesting auto so we can test pathing and other auto-related things more quickly and easily
    -Fixed autos so they will always be facing the correct rotation for Field Centric drive to take over properly
        -Previously you would need to reset yaw at the start, now its oriented correctly at the end of auto so that isn't needed

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.5.0 (11/22/2026)
    -Removed un-needed testing OpModes
    -Added a random testing to test various things needed (will be changed often as different things need testing)
    -Added stopAll to OpModeUtils, so we can "turn off" (stop doing things) with the call of a method
    -Added distance sensor to detect number of balls intaken
        -If we are holding 4, will reverse intake for a little bit to eject potential overpossesed balls
        -Will not allow intake to function unless balls stored is less than 4
        -End shooting will reset ball stored to allow you to intake again
    -Added average error calculation to the PID, used to detect error spikes indicative of game elements being shot
        -tracks game elements being shot so we can maintain an accurate ball stored counter
    -Added comments to very confusing intake code
    -When AprilTags aren't detected during AprilTag drive, it will now sweep back and forth instead of just spinning
        -This still gives us extra tolerance on facing direction, but reduces the "useless" time
        -We will have to start of somewhat aligned though, previously you could start in any orientation
        -Sweep isn't working the most consistently it seems, might need to be fixed on the field
    -April tag detection and alignment fixed, however VisionPortal sucks, and thus it can't find AprilTags often, so its not even that useful

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.4.1 (11/21/2026)
    -FOLLOW UP PATCH TO PREVIOUS (this may be akin in size an update, but is 1.4.1 because its a follow-up)
    -Fixed field-centric drive (was using degrees instead of radians lol)
        -Is working by the looks of things
        -Added the option for field-centric drive into Main TeleOp
    -Fixed pollen release servo stuttering
    -Fixed auto pathing to a fairly large extent
    -Tuned the PID, pretty consistent
    -Added safe and risky FirstTipAutos (safe = just move, risky = go for park)
        -Disconnects usually happen during movement, and also we dont want to interfere with our teammates
        -Parking in auto is not critical, ideally we just move to get the leave points
        -If our teammate doesnt have an auto, we need to go risky to have a chance at making the RP
    -We flipped the camera right-side up, so code has been fixed to relfect that
    -Some minor changes to AprilTagWebcam to improve easy of computation
    -Added code to deal with flower arm (which is now a motor and not a series of servos)
        -Was later removed due to flower arm not working correctly

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.4.0 (11/19/2026)
    -Some slight fixes to Autos (having tested on a carpet means everything is overshooting now!)
    -Made FirstTipAuto and SecondTipAuto, to reduce code repetition
    -Added telemetry to main TeleOp to assist in debugging AprilTag alignment
    -Changed telemetry to remove useless stuff and add usefull stuff that was for some reason missing
    -Added OpMode to test field-centric drive
        -didn't work on the first go around
    -Renamed folders for clarity
    -Slightly changed flywheel PID constants due to consistent undershooting
    -Fixed an issue with AprilTag detection not detection valid tags 
        -The camera being upside-down means roll must be greater than 90 for the tag to be "face-up"
    -INCOMPLETE UPDATE, WILL PROVIDE A FOLLOW UP PUSH SHORTLY (HOPEFULLY LATER TODAY)

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.3.0 (11/15/2026):
    -Fixed PID tuning OpModes to further improve ease of tuning
    -Fixed PIDController class to remove outdated and unneeded code
        -This required an update to OpModeUtils and other OpMode classes
    -Tuned PID (mostly). Might need another tuning later when flywheel is fixed

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.2.0 (11/14/2026):
    -Remembered to add v1.1.1 to changelog
    -Fixed changelog for version 1.1.1 to more accurately represent what changed
    -Reordered the changelog so newer versions are on top
    -Added dates to changelog (commit dates)

    -Fixed auto pathing (tested on a carpet so it might not work, but should be generally accurate)
    -Added "GenericAuto" class that Autos can extend, which provides some helpful methods
        -Note that the move() method does not actually move the correct amount of tiles (slightly short)
        -However, it works, so this will only be fixed if other Auto paths conflict later on
        -Basically, this issue is noted and deemed not worthy of a fix quite yet
        -This could all change when we actually test on the field, who knows
    -Fixed shooting intervals in Auto so it starts moving as soon as it's done shooting
    -Fixed an issue that it wouldn't stop shooting until the end of the auto
    -Ensured that failing to detect AprilTags does in fact result in omitting the shooting step

    -Fixed intake power being too high and occasionally launching balls too far
    -Removed some useless telemetry output
    -Fixed a slight mistake that Precision mode did nothing because it was actually checking isPollenShooting (whoops lol)
    -Refactored some AprilTag detection stuff for code cleanliness's sake

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.1.1 (11/12/2026):
    -Fixed changelog for version 1.1.0 to more accurately represent what changed

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.1.0 (11/12/2026):
    -Improved PID tuning classes to show more info
    -Attempted to tune PID and failed (fairly untuned, will require more testing)
    -Moved valid tag detection to AprilTagWebcam and refactored code accordingly
    -Added Max Power Mode to shooting so we can shoot balls even if flywheel is worn down (plastic buildup from poor-quality balls)
    -Added a changelog so I don't have to write the changes in the commit message (also to keep track of my changes)

-------------------------------------------------------------------------------------------------------------------------------------------------------------
# VERSION 1.0.0 (11/09/2026) - INITIAL COMMIT:
    -Code from halfway through the season
    -Includes code to drive, intake, shoot (PID tuned), AprilTag detection, and some simple Autos
    -This is not at all the first version, but it is the first I've commited, so I will start version counter from here