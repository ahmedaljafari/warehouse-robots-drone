# Warehouse robots and drone

A 3D simulator that runs in a web browser. Three mobile robots carry boxes in a warehouse and find their way around obstacles. A camera drone flies along the shelves and checks the stock.

**[Open the simulator in your browser](https://ahmedaljafari.github.io/warehouse-robots-drone/)**

![The warehouse with robots, lidar and planned routes](images/overview.jpg)

*Pe scurt, în română: simulator 3D cu trei roboți mobili care duc cutii și ocolesc obstacole, și o dronă care verifică stocul din rafturi.*

## Try this

- Click the floor to drop a box in front of a robot. The robots do not know about it until a lidar sees it, then they plan a new route.
- Turn up the wind and watch the drone tilt to hold its line.
- Look through the drone camera. Labels turn green (box there), grey (empty, as booked) or red (box missing).

| Robot | Drone | Drone camera |
| --- | --- | --- |
| ![Robot](images/robot.jpg) | ![Drone](images/drone.jpg) | ![Drone camera](images/camera.jpg) |

## How it works

**Mobile robots**
- Two driven wheels, with speed, acceleration and turning limits
- Lidar: 72 beams, 5 m range, tested against the real scene. New obstacles go on a map that all robots share
- Route planning: A* on a 0.2 m grid, with a preference for the right side of the aisle, then straightened
- Traffic: each robot claims the floor it needs to stop safely, and no other robot may enter it. A robot that waits too long plans a way around

**Drone**
- Rigid body with four rotors, motor delay, air drag and wind
- Control in steps: position, speed, tilt, turning rate, then thrust for each motor
- A label counts only if it is near, in front of the camera and not hidden
- The drone flies back when the battery is low, then goes on where it stopped

## Tests

`node test/run.js 1` checks the simulation without the 3D page: no contact between robots, shelves and boxes, no deadlock, all 192 labels read, and the drone back on its pad before the battery is empty. It also drops random boxes and uses the strongest wind.

## Run it on your computer

```
git clone https://github.com/ahmedaljafari/warehouse-robots-drone.git
cd warehouse-robots-drone
python -m http.server 8000
```

Then open http://localhost:8000. You need an internet connection, because three.js and the font load from the web.

## Files

| File | What it does |
| --- | --- |
| `core.js` | The simulation: lidar, routes, traffic, drone flight |
| `scene.js` | 3D drawing |
| `app.js`, `index.html` | Page and controls |
| `test/run.js` | Checks |

## Limits

This is a simulation, not software for real robots. The robots know their own position exactly, so there is no localization or SLAM. The drone also knows its exact position and has no sensor noise. The sizes, weights and battery are example values.

Built with the help of Claude. Uses [three.js](https://threejs.org) (MIT licence).
