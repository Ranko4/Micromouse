# Micromouse

Maze-solving robot for the IEEE Micromouse competition. Uses flood fill and DFS to navigate a 16×16 grid maze, with PID motor control to keep it centered between walls.

Co-leading this project for Berkeley IEEE. The code runs on an STM32F4 — the sensor and motor functions are stubbed out here so you can compile and test the algorithms on a laptop without the actual hardware.

## How it works

The robot has 3 IR sensors (left, front, right) that detect walls. It runs in two phases:

**Exploration** — DFS to discover the maze. The mouse wanders around mapping walls as it goes. Has a slight right-wall-following bias which tends to work well in competition mazes. Not the fastest exploration strategy but it guarantees every reachable cell gets visited.

**Speed run** — flood fill for the optimal path. BFS from the goal cells outward gives each cell a distance value. The mouse just follows the gradient downhill toward the center. Simple but effective — guaranteed optimal given the known wall data.

**Motor control** — PID keeps the robot centered in corridors using IR sensor feedback. P handles immediate correction, I fixes steady-state drift, D dampens oscillation. Added anti-windup on the integral term and a low-pass filter on the derivative because the raw sensor noise was making the motors vibrate.

## Files

```
src/
├── micromouse.h    -- structs, defines, function declarations
├── maze.c          -- maze init, wall management, ascii printer
├── floodfill.c     -- flood fill (BFS from goal outward)
├── dfs.c           -- DFS exploration + pathfinding
├── pid.c           -- PID controller with anti-windup + derivative filter
├── mouse.c         -- mouse state and movement primitives
├── sensors.c       -- IR sensor interface (stubs for simulation)
└── main.c          -- random maze generator + simulation driver
```


## Hardware

- **MCU:** STM32F405RG (ARM Cortex-M4, 168MHz)
- **Sensors:** 3× Sharp GP2Y0A41SK0F IR rangefinders
- **Motors:** 2× N20 micro gear motors + DRV8833 dual H-bridge
- **Control loop:** 1kHz (1ms period)
- **Maze:** IEEE standard 16×16, 18cm cell pitch

The sensor calibration constants in `sensors.c` came from taping the robot to a ruler and slowly moving walls closer while recording ADC values.

## Things I'd improve

- Diagonal movement would be a huge speed boost but the turning geometry gets complicated
- Would like to try modified flood fill for exploration instead of pure DFS
- Velocity profiling for smooth acceleration through turns

## License

MIT
