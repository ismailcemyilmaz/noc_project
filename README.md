# TiltHex impedance control against a wall

## What it is

Impedance control of a fully actuated tilted hexarotor (TiltHex) pressing against a wall in Gazebo,
built on telekyb3 / GenoM3. NOC (Numerical Optimization for Control) course project, Politecnico di Milano.

## Controller

The uavpos position law

    f_d = m a_r + Kbar_p (p_r - p) + Kbar_v (v_r - v) + m g z

is already an impedance with desired inertia M_d = m. The uavpos gains (Kbar_p, Kbar_v) stay fixed;
a per-axis stiffness K and damping K_V are obtained by **reference shaping**. Every control period,
using the measured p and v, the script sends uavpos

    p_r = p + Kbar_p^-1 K   (p_d - p)
    v_r = v + Kbar_v^-1 K_V (v_d - v)
    a_r = a_d

so that `f_d = m a_d + K (p_d - p) + K_V (v_d - v) + m g z`. In steady contact the force on the wall is
`F = K_x (x_d - x)`. With K = Kbar the shaping is the identity.

    maneuver/desired ─► [script: hold + reference shaping] ─► noc_ref ─► uavpos/reference
    pom/frame/robot  ─► script, uavpos/state, uavatt/state, phynt/state
    uavpos/uav_input ─► uavatt ─► rotorcraft ─► Gazebo
    rotorcraft/rotor_measure ─► uavatt ─► wrench_measure ─► phynt (wrench observer, logged only)

## Setup from scratch

Tested on an Ubuntu host (x86_64). Everything runs inside the `tk3lab` Docker container; nothing besides
Docker and git is installed on the host. About 30 GB of free disk space is needed during step 4
(14 GB archive + 15 GB loaded image); the archive can be deleted afterwards. Not tested on macOS or
Windows; Apple Silicon (ARM) machines cannot run this x86_64 image.

### 1. Install Docker Engine

Official apt repository ([docs.docker.com/engine/install/ubuntu](https://docs.docker.com/engine/install/ubuntu/)):

```sh
sudo apt-get update
sudo apt-get install -y ca-certificates curl git
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}") stable" \
  | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

Allow your user to run Docker without `sudo`:

```sh
sudo usermod -aG docker $USER
```

Log out and log in again (or reboot), then check:

```sh
docker run hello-world
```

### 2. Get the image file

Get `tk3lab-ionic-0.2.tar.gz` from `<IMAGE_SOURCE>`. It is course material and is not part of this
repository. If a `tk3lab-ionic-0.2.tar.gz.sha256` file comes with it, keep it in the same folder: it is
verified on load.

### 3. Clone this repository

```sh
git clone https://github.com/ismailcemyilmaz/noc_project.git && cd noc_project
```

### 4. Load the image (once)

```sh
sh load_image.sh /path/to/tk3lab-ionic-0.2.tar.gz
```

This takes a few minutes. If the image `art/tk3lab:ionic-0.2` is already loaded, the script does nothing.
Check with `docker image ls art/tk3lab`.

### 5. Start the container

```sh
sh run_container.sh
```

Leave this terminal open: the container runs as long as this command runs. When it prints
`Open http://127.0.0.1:6080 via web browser`, open **http://127.0.0.1:6080** in a browser on the host.
This is noVNC: a Linux desktop of the container in the browser tab. Click *Connect* if asked.

- The folder of this repository (the one containing `run_container.sh`) appears inside the container as
  `/shared-workspace` (also `~/tk3lab-ws`). Files written there (logs) are visible on the host and vice versa.
- To open a terminal inside the container: double-click the **Terminator** icon on the noVNC desktop.
  You need two terminals; open a second one the same way (or split Terminator with Ctrl+Shift+E).

All following commands are typed in terminals **inside noVNC**, not on the host.

### 6. Terminal 1: simulation

```sh
sh /shared-workspace/sim_noc.sh
```

This starts the GenoM3 components and Gazebo. When the Gazebo window shows the TiltHex and the wall,
press **Play** (▶, bottom left of the Gazebo window). Leave it running.

### 7. Terminal 2: flight

```sh
python3 -i /shared-workspace/impedance_hexa_fa.py
```

then, at the Python prompt:

```python
>>> simulation()
```

The script connects the components, takes off and flies the scenario below, then lands and saves the logs.

### 8. Result and logs

See [Expected result](#expected-result). Logs and `simulation_data.npz` are written to
`/shared-workspace/logs/noc/impedance_simple/`, i.e. `logs/noc/impedance_simple/` in this folder on the host.

### 9. Stopping

- Terminal 1 (noVNC): Ctrl+C stops Gazebo and the components. Exit Python in Terminal 2 with Ctrl+D.
- Host: `docker stop tk3lab` (or Ctrl+C in the terminal running `run_container.sh`). The container is
  removed on stop; the files in this folder stay.

## Scenario

Hover, approach, square on the wall (contact target x_d = 1.55 m), retract, land
(same waypoints as lab 06a).

## Expected result

With K = Kbar (flight of 2026-11-30):

- tip on the wall at body x = 1.37 m, so d0 = x_d − x = 0.18 m;
- K_x d0 = 0.91 N, in agreement with the 0.911 N measured by an F/T sensor in an earlier run;
- wrench observer estimate 0.8–0.9 N;
- lands at x ≈ 0.27 m: the last waypoint lowers x and z together and the ground (body z = 0.24 m) is
  reached first (same waypoints as lab 06a).

Note: the K_x d0 and wrench observer values are estimates, not measurements.

## Changing the impedance

Set `K` and `K_V` at the top of `impedance_hexa_fa.py`. Example: K_x = 8 N/m with damping ratio 0.7
gives K_V_x = 2 · 0.7 · sqrt(2.72 · 8) = 6.53 N s/m. Keep `Kixy = 0`.

## Troubleshooting

- `permission denied while trying to connect to the Docker daemon socket at unix:///var/run/docker.sock`
  → your user is not in the `docker` group yet: run `sudo usermod -aG docker $USER`, then log out and in.
- `Error: image not found: art/tk3lab:ionic-0.2` → load the image first (step 4).
- `container name "/tk3lab" is already in use` → another tk3lab container is running: `docker stop tk3lab`.
- `port is already allocated` / port 6080 already in use → another container or program uses port 6080:
  `docker ps` to find it, `docker stop tk3lab` (or stop that program).
- noVNC page blank or "Failed to connect" → the desktop needs a few seconds after start: wait and reload
  the page. Check that `run_container.sh` is still running.
- `/shared-workspace` is empty → the container was not started with this repo's `run_container.sh`:
  stop it and run `sh run_container.sh` from this repository.
- `simulation()` hangs at "Waiting 5s" / setup → Gazebo Play was not pressed, or `sim_noc.sh` is not running.
- `python3: can't open file` → run from `/shared-workspace` or give the full path.

## Files

- `impedance_hexa_fa.py` — flight script: 06a setup, impedance by reference shaping, scenario, logging.
- `sim_noc.sh` — starts the GenoM3 components, genomixd and Gazebo with the wall world (inside the container).
- `run_container.sh` — starts the tk3lab container with this folder mounted as `/shared-workspace` (host).
- `load_image.sh` — loads the tk3lab image archive into Docker, once (host).
- `gazebo/models/noc-tilthex/` — TiltHex model with end effector and force/torque sensor.
- `gazebo/worlds/noc-wall-world.world` — Gazebo world with the wall and the TiltHex.
- `LICENSE` — MIT license.

## Credits and license

Course: Numerical Optimization for Control, Prof. Lorenzo Fagiano, Politecnico di Milano, 2026–27.

Team: `<TODO>`

Origin: [ismailcemyilmaz/noc_project](https://github.com/ismailcemyilmaz/noc_project). Upstream:
[gizemdogafiliz/Aerial-Robotics-FromHoverToContact](https://github.com/gizemdogafiliz/Aerial-Robotics-FromHoverToContact),
the lab work of **Gizem Doğa Filiz** on which this project is built. Labs 1–5b are in the git history
(`git show b39a541:src/<lab>/...`).

Intellectual credit for the lab design, course material, `tk3lab` Docker image and `telekyb3` belongs to:

- Dr. **Marco Tognon** and Dr. **Gianluca Corsini**, RAINBOW Team, Inria / IRISA / Université de Rennes, lecturers of *Aerial Robotics - Advanced Topics in Automation and Control Engineering* (Politecnico di Milano, 2025–26).
- The authors of [`telekyb3`](https://git.openrobots.org/projects/telekyb3) and its [GenoM3](https://www.openrobots.org/wiki/genom3) components (LAAS-CNRS, IRISA-Inria, University of Twente, University College London), in particular **Anthony Mallet** (LAAS-CNRS). No component was implemented here.
- The container scripts `tk3lab-run` and `tk3lab-load`, from which `run_container.sh` and `load_image.sh` are derived, are by Gianluca Corsini, © 2026 IRISA (CNRS/INRIA), BSD-style license.

The wrench observer and admittance filter design follows:

> T. Tomić, C. Ott, and S. Haddadin, "External Wrench Estimation, Collision Detection, and Reflex Reaction for Flying Robots", *IEEE Trans. on Robotics*, vol. 33, no. 6, pp. 1467–1482, Dec. 2017. [DOI](https://doi.org/10.1109/TRO.2017.2750703)

> A. De Luca, A. Albu-Schäffer, S. Haddadin, and G. Hirzinger, "Collision Detection and Safe Reaction with the DLR-III Lightweight Manipulator Arm", IROS 2006. [DOI](https://doi.org/10.1109/IROS.2006.282053)

Released under the MIT License. Original lab code © 2026 Gizem Doğa Filiz; NOC project files of this repository (`impedance_hexa_fa.py`, `sim_noc.sh`, `run_container.sh`, `load_image.sh`, `gazebo/models/noc-tilthex`, `gazebo/worlds/noc-wall-world.world`) © 2026 the project team, except that `run_container.sh` and `load_image.sh` are derived from `tk3lab-run` / `tk3lab-load` by Gianluca Corsini, © 2026 IRISA (CNRS/INRIA), BSD-style license (header kept in the files). See [`LICENSE`](LICENSE).
