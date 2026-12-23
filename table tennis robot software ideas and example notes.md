

// Translated Table Tennis Plays (really these are still just elements of practice drills)
// Side to Side Sweep
// Left Spin
// Right Spin
// Back Spin
// Forward SPin           
// Need to move the up/down & L/R ranges to EEPROM, as these will be transient and a pain to re-compile the program to lock in. the rest of the settings once dialled in shouldnt then need to be altered in the future
// ie left to right "points" of the mapped 180degrees.... or ball speeds, etc
                                         // How much forward to put in by default
// Define Vertical Range to still keep the ball on the table        // does that value change based on forward/back spin
// Define Horizontal Range to still keep the ball on the table      // does that value change based on left/right spin
// Define the speed of the motors based on the speed of the ball into a Hi - Medium - Low - Custom?
            // once the above ranges are defined, the map function could then be used to target set points on the table, 1-5 positions left to right or near the net to long near the baseline....
            // ultimately, then the range can be tweaked if needed, depending on how to robot is mounted or table it's used on and the drills, etc dont need to change.
            // map(value, fromLow, fromHigh, toLow, toHigh) random(min, max)
            // pulselength = map(degrees, 0, 180, SERVOMIN, SERVOMAX);

// To summarize most of these "Define" points many of them translate to a "capture the real world config setting" for that Parameter / variable. These notes were quite fluid braindumps and thinking out loud.

// Define the translation of the speed of the motors based on the speed of the ball into a Hi - Medium - Low - Custom assignment?
// obviously once a ball speed goes past a certain speed it's going to miss the table, thusly
//      do i need a relationship between past a certain speed, tilt the head down by X amount for each to ensure correct consistent results?
//      Does adding more topspin or backspin allow additional speed to be imparted, (in reality... yes, does this translate to the machine tho ?)ie if spin is enabled does that unlock Extra-Hi or Ludacrously-Hii Speed???

Geometry of machine head movement to where what table location the head is pointing at
----------------------------------------------------------------------------------------------
//left = forehand    - 15 degrees (to 100mm before baseline)     - 22.5 degrees (840mm before baseline)             + 7.5 degrees between points 
//center               0
//right = backhand   + 15 degrees (to 100mm before baseline)     + 22.5 degrees (840mm before baseline)
// total             - 30 degrees    (5 Points)                  - 45 degrees                                        (7 Points)


//                UP - 29 Degrees                   // these were just servo mechanism movement limits, thgese  are not translated to table geometry locations
//              DOWN - 13 degrees
// total             - 42 degrees



// Initial Drill Selection
//1. Fixed Mode – various kinds of serve land continuously at one point to be chosen from 1-5 points from left to right on the entire width of the court
//2. Random Mode – Balls land randomly on 5 possible points on the entire width of the table.
//4. 2 Point Mode – Allows balls to land L/R 2-point on the entire width of the table.

// 9 spin modes to choose:
//Topspin,
//backspin,
//Left-side spin,
//left-side topspin,
//left-side backspin,
//right-side spin,
//right-side topspin,
//right-side backspin
//no spin (straight).


// Tasks / Coding to complete
// find the answer to the outstanding questions, 
    // relationship of ball speed vs spin
    // relationship between top > bottom motor speed, same throttle but reversed direction on 1 vs other or what spins need what speeds??
    // relationship of speed to up/down head movement in conjunction w/spin in previous point
// Define the 3 drills above into code                                                                      V1
// Define the 9 spin mode presets into code

// create menu structure to control all of this
// 0 Start - (Sample)
// 1 select spin mode 
// 2 select ball speed
// 3 select drill



// Define the 26 drills from Word doc into code (or consolidate them)                

// include a ball sensor in the output path (ir or othertype) to know when a ball has been fired, to then move the head to next position or to trigger various functions                                                     


## Below - 3 commercially available machines, brief dumps from the owners manuals. (where Word doc is referenced above, this is that doc converted to markdown) #####



## Y&T V-989H Table Tennis Robot with Recycling Net and Balls

- Programmable combination with 9 different spins
- Serve curve is controlled from control box and can produce each ball with different spin. E.g. First ball is short, backhand, underspin and Second ball is long ball, forehand, topspin, as with Third, Fourth and however many balls in the sequence you have set -  which is like playing a point with a real person - LED light spin indicator 
- Serve frequency and speed: 25-90Balls/min, 4-50m/sec, Double-wheel adjustment
- Serve curve: Adjustable high or low level (from APP or control box No need to turn the knob, manually)
- Landing spot: Programmable from 1 to 11 (long/short)
- Various serve sequence: 9 slots for storing self-programmed sequences (landing spot, spin, speed, loop, and ball count), 30 sets of preset sequences , https://www.youtube.com/watch?v=7CWMPtR6X40

https://powerpong.com.au/pages/app

## TTW M01 Table Tennis Robot – Table Tennis World Australia

Double Spin Technology ensures different degrees of speed, curve and spin are served. The technology can also set the straight (no spin) serve that the other serving machines with the single spin are unable to provide.
Serves can be set landing on 1-5 points from left to right on the entire width of the court. Press Left or Right keys on the remote control to select the landing point(s) desired.
Serve Frequency – 30-100
Serving Speed – 4-40
Program mode allows players to set the combination o serves based on the desired level of difficulty.
There are 4 serving modes to choose:
1. Fixed Mode – various kinds of serve land continuously at one point to be chosen from 1-5 points.
2. Random Mode – Balls land randomly on 5 possible points on the entire width of the table.
3. Program Mode – Allows players to set the combination of serves based on the desired level of difficulty.
4. 2 Point Mode – Allows balls to land L/R 2-point on the entire width of the table.

9 spin modes to choose: 
Topspin, 
backspin, 
left-side spin, 
left-side topspin, 
left-side backspin, 
right-side spin, 
right-side topspin, 
right-side backspin 
no spin (straight).

## V2
** differentiate between shot (  bouncing on opponents side)and aserve (bouncing once before the net and then after) > what physics / calibration fields are quireed to dial this in
** refer tp Y&T V-989H  notes above for bounce position
** is there a speed config var for agitator stepper
 

## The Power Pong App - Power Pong Australia

Table 3-1 Drill # 	Drill Description 
1 	Topspin to FOREHAND 
2 	Topspin to BACKHAND 
3 	Topspin to FOREHAND/BACKHAND 
4 	Topspin to FOREHAND, Topspin to MID 
5 	2 Topspins to BACKHAND, 1 Topspin to FOREHAND 
6 	2 Topspins to BACKHAND, 2 Topspins to FOREHAND 
7 	Topspins to BACKHAND, Mid, BACKHAND, FOREHAND 
8 	Heavy Topspin to BACKHAND 
9 	Heavy Topspin to BACKHAND, Mid, FOREHAND 
10 	Topspin Random 
11 	Backspin to BACKHAND 
12 	Backspin to FOREHAND 
13 	Backspin to BACKHAND, Mid, FOREHAND 
14 	Backspin Random 
15 	Heavy Backspin to Mid 
16 	Heavy Backspin to Random 
17 	Backspin to FOREHAND, Heavy Backspin to FOREHAND 
18 	No Spin to FOREHAND 
19 	Smash to BACKHAND 
20 	Smash to FOREHAND, BACKHAND 
21 	Smash Random 
22 	Topspin Lob to FOREHAND 
23 	Topspin Lob to FOREHAND, BACKHAND 
24 	Backspin Lob to BACKHAND 
25 	Backspin Serve to BACKHAND 
26 	Backspin Lobs Random 

