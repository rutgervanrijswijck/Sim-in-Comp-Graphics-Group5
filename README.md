# Sim-in-Comp-Graphics-Group5

Project 1 particle-system implementation for 2IMV15 Simulation in Computer Graphics.

## Build

On Windows with MinGW/MSYS installed:

```sh
make
bin/project1.exe
```

An optional timestep can be supplied as the first argument, or as the second argument for compatibility with the original `N dt d` skeleton arguments:

```sh
bin/project1.exe 0.006
bin/project1.exe 64 0.006 5
```

## Runtime Controls

- `space`: pause/resume simulation
- `c`: reset the current scene
- `d`: toggle PNG frame dumping to `snapshots/`
- `q`: quit
- `1`: generalized rod/wire constraint demo
- `2`: 2D cloth scene
- `3`: angular-spring hair scene
- `e`: Euler integrator
- `m`: midpoint integrator
- `r`: Runge-Kutta 4 integrator
- `i`: implicit CG integrator
- `g`: toggle gravity
- `s`: toggle spring forces
- `x`: toggle constraints
- `u`: toggle mouse spring interaction
- `w`: toggle horizontal cloth force
- `l`: toggle cloth wall collision
- `a`: toggle angular springs
- `h`: toggle hair collision
- `f`: toggle rod constraint formulation between squared distance and length/sqrt form
- `v`: toggle velocity-vector visualization
- `+` / `-`: increase/decrease timestep

Left-click and drag a particle to attach the mouse spring.

## Implemented Features

- Generalized force vector with gravity, damped springs, mouse spring, horizontal cloth force, and angular springs.
- Generalized constraint vector with rod, circular wire, pin, and horizontal sliding-line constraints.
- Runtime-selectable Euler, midpoint, RK4, and implicit CG integration.
- Rectangular cloth with structural, shear, and bending springs, sliding top-line constraints, pinned corners, horizontal forcing, and vertical wall collision.
- Hair-like strand built from distance springs and angular springs with simple circular collision.
- Feature toggles for the required demo verification points.
