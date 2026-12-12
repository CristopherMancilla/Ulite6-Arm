# Ulite6_arm with blockchain Project

ROS 2 workspace packages for the **UFactory Lite 6** arm (Gazebo simulation and
real robot) plus the **RobotFinance** blockchain layer (Hardhat / Solidity) that
pays for drawing jobs, manages the robot's materials budget and mints an NFT
certificate for every finished drawing.

## Directory path of project
```bash
~/ros2_ws/src/ulite6_arm
```

## Repository layout

| Directory | Contents |
|-----------|----------|
| `ulite6_arm/` | Meta-package |
| `ulite6_arm_description/` | URDF / meshes of the Lite 6 |
| `ulite6_arm_gazebo/` | Gazebo world, controllers and drawing tests in simulation |
| `ulite6_arm_moveit_config/` | MoveIt 2 configuration |
| `ulite6_arm_bringup/` | Real-robot driver (xArm Python SDK) and launch files — see [ulite6_arm_bringup/README.md](ulite6_arm_bringup/README.md) |
| `ulite6_arm_system_tests/` | System tests |
| `uf_ros_lib/` | UFactory ROS helper library |
| `robot_blockchain/` | **Blockchain libraries**: smart contracts and Hardhat scripts — see [robot_blockchain/README.md](robot_blockchain/README.md) |
| `PID_TUNING.md`, `PID_TUNING_graficas/` | External PID loop tuning procedure and plots |

## Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

`robot_blockchain/` contains a `COLCON_IGNORE` file, so `colcon` skips it.

## Ulite6 Gazebo

### Start simulation in Gazebo environment
```bash
cd ~/ros2_ws
ros2 launch ulite6_arm_gazebo ulite6_table_gazebo.launch.py
```

### Start trajectory test in Gazebo
Execute a trajectory test in Gazebo: the robot draws a 15.0 x 15.0 cm square and
an equilateral triangle of height 15 cm.

```bash
cd ~/ros2_ws
ros2 launch ulite6_arm_gazebo ulite6_draw_square.launch.py
```

To see which JointTrajectoryController is executing the command:

```bash
ros2 control list_hardware_interfaces
```

`joint{i}/velocity` must be shown in the terminal.

### Run a job trajectory in simulation
```bash
ros2 launch ulite6_arm_bringup ulite6_sim_run_trajectory.launch.py
```

## Ulite6 real robot

Default robot IP: `192.168.1.163`. Full instructions (move to p0, verify the
work square, draw the canvas, run a job trajectory, PID loop) are in
[ulite6_arm_bringup/README.md](ulite6_arm_bringup/README.md).

```bash
ros2 launch ulite6_arm_bringup ulite6_real_robot.launch.py
```

## Blockchain libraries (`robot_blockchain/`)

Local simulation of the robot's financial management on an Ethereum-compatible
chain (Hardhat node).

### Smart contracts (`robot_blockchain/contracts/`, Solidity 0.8.28)

| Contract | Purpose |
|----------|---------|
| `RobotToken.sol` | ERC-20 token **RBT** used by customers to pay for drawings |
| `RobotFinance.sol` | Services, income/expenses, inventory (paper, markers), autonomous material purchases and preventive maintenance payments |
| `RobotNFT.sol` | ERC-721 certificate minted to the customer when a drawing is finished |

### Libraries / dependencies (`robot_blockchain/package.json`)

| Package | Version | Use |
|---------|---------|-----|
| `hardhat` | ^3.11.0 | Local node, compilation, script runner |
| `@nomicfoundation/hardhat-ethers` | ^4.0.15 | Hardhat ↔ ethers integration |
| `ethers` | ^6.17.0 | Contract interaction from the scripts |
| `@openzeppelin/contracts` | ^5.6.1 | Audited ERC-20 / ERC-721 base contracts |
| `typescript` | ~6.0.3 | Scripts language |
| `@types/node` | ^22.20.1 | Node typings |

Requires Node.js (≥ 22 recommended) and npm.

### Install
```bash
cd ~/ros2_ws/src/ulite6_arm/robot_blockchain
npm install
npx hardhat compile
```

### Run locally
Terminal 1 — local chain (keep it running):
```bash
npx hardhat node
```

Terminal 2 — deploy and simulate:
```bash
npx hardhat run scripts/deploy.ts --network localhost   # writes deployments.json
npx hardhat run scripts/simulation.ts --network localhost
npm test                                                 # autonomous purchase test
```

Redeploy whenever the contracts change or the node is restarted.

### Scripts (`robot_blockchain/scripts/`)

| Script | Purpose |
|--------|---------|
| `deploy.ts` | Deploys the three contracts, funds test accounts with 2,000 RBT, registers inventory |
| `simulation.ts` | End-to-end demo of the financial flow |
| `finalize-order.ts` | Finalizes a job (`ORDER_JSON` env var): consumes materials, restocks, mints NFT |
| `test-autonomous-purchase.ts` | Automated test (purchase, sufficient stock, missing material, insufficient funds, NFT ownership) |
| `financial-dashboard.ts` | Prints the robot's financial state |
| `check-balance.ts`, `fund-eth.ts`, `transfer-rbt.ts` | Helpers (`DESTINO`, `MONTO` env vars) |

### Web → robot → NFT flow
1. The customer pays RBT through the web page and uploads an image.
2. The trajectory node generates the drawing path from the image coordinates and
   the arm draws it (simulation or real robot).
3. The robot client reports `in_progress` / `completed` to the backend
   (`POST http://127.0.0.1:3000/job/<JOB_ID>/status`).
4. On completion the backend runs `finalize-order.ts`, which records the
   expenses and mints the NFT to the customer.

> The wallets in `deployments.json` are Hardhat's public default test
> accounts — never use them on a real network.
