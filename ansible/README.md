# Ansible Setup Playbooks

This directory contains Ansible playbooks for configuring different types of AuNa development and deployment environments.

## Available Playbooks

### 1. `remote_desktop_setup.yml` - Remote Desktop Development

**Purpose**: Configure a desktop workstation for remote development, simulation, and teleoperation without physical F1/10 hardware.

**Use Cases**:
- Developer workstations for simulation and testing
- Remote control of simulated robots in Gazebo
- RViz visualization and debugging
- Testing PS4 controller integration

**What it configures**:
- ✅ NTP time synchronization
- ✅ User permissions for input devices (`input` group)
- ✅ PS4 DualShock 4 controller support (USB and Bluetooth)
- ✅ Bluetooth setup for wireless PS4 controller
- ✅ Udev rules for controller device management

**Requirements**:
- Ubuntu 22.04 or compatible Linux distribution
- PS4 DualShock 4 controller (optional, for teleoperation)
- Ansible installed (`sudo apt install ansible`)

**Usage**:
```bash
cd ansible
ansible-playbook remote_desktop_setup.yml --ask-become-pass
```

### 2. `f110_host_setup.yml` - Physical F1/10 Car

**Purpose**: Configure a host machine connected to physical F1/10 race car hardware.

**Use Cases**:
- Physical F1/10 race car deployment
- Hardware-in-the-loop testing
- Real-world autonomous driving experiments

**What it configures**:
- ✅ NTP time synchronization
- ✅ Network profile for Hokuyo LIDAR sensor (192.168.0.15/24)
- ✅ User permissions for serial and input devices (`dialout` and `input` groups)
- ✅ VESC motor controller udev rules and device symlinks
- ✅ PS4 DualShock 4 controller support (USB and Bluetooth)
- ✅ Bluetooth setup for wireless PS4 controller
- ✅ Udev rules for hardware device management

**Requirements**:
- Ubuntu 22.04 or compatible Linux distribution
- Physical F1/10 hardware:
  - VESC motor controller (USB connection)
  - Hokuyo LIDAR sensor (Ethernet connection via `enP8p1s0` interface)
  - PS4 DualShock 4 controller (optional, for manual control)
- Ansible installed (`sudo apt install ansible`)
- Ethernet interface named `enP8p1s0` available for LIDAR connection

**Usage**:
```bash
cd ansible
ansible-playbook f110_host_setup.yml --ask-become-pass
```

## Component Comparison

| Component | Remote Desktop | Physical Car |
|-----------|---------------|--------------|
| NTP Time Sync | ✅ | ✅ |
| PS4 Controller | ✅ | ✅ |
| Bluetooth Support | ✅ | ✅ |
| `input` Group | ✅ | ✅ |
| `dialout` Group | ❌ | ✅ |
| VESC Motor Controller | ❌ | ✅ |
| Hokuyo LIDAR Network | ❌ | ✅ |
| Hardware Device Access | ❌ | ✅ |

## PS4 Controller Bluetooth Pairing

After running either playbook, pair your PS4 controller wirelessly:

1. **Open Bluetooth manager**:
   ```bash
   bluetoothctl
   ```

2. **Enable Bluetooth and scanning**:
   ```
   [bluetooth]# power on
   [bluetooth]# agent on
   [bluetooth]# default-agent
   [bluetooth]# scan on
   ```

3. **Put PS4 controller in pairing mode**:
   - Hold **SHARE** button + **PS** button for 3-5 seconds
   - The light bar will flash white rapidly

4. **Find the controller MAC address**:
   ```
   [bluetooth]# devices
   ```
   Look for "Wireless Controller" in the list

5. **Pair and trust the controller** (replace XX:XX:XX:XX:XX:XX with actual MAC):
   ```
   [bluetooth]# pair XX:XX:XX:XX:XX:XX
   [bluetooth]# trust XX:XX:XX:XX:XX:XX
   [bluetooth]# connect XX:XX:XX:XX:XX:XX
   ```

6. **Exit bluetoothctl**:
   ```
   [bluetooth]# quit
   ```

The controller should now auto-connect when you press the PS button.

## Docker Integration

After running the appropriate playbook, you can use Docker Compose profiles:

### Remote Desktop (Simulation)
```bash
# Start Gazebo simulation
docker compose --profile sim_scenario_1 up

# Start RViz for visualization
docker compose --profile rqt up

# Use PS4 controller with simulation
docker compose --profile ps4_controller up
```

### Physical Car
```bash
# Start physical car stack
docker compose --profile physical_car up

# Add PS4 controller for manual control
docker compose --profile ps4_controller up
```

## Troubleshooting

### Permission Denied Errors
- Ensure you ran the playbook with `--ask-become-pass` (sudo privileges required)
- Log out and log back in for group membership changes to take effect
- Check group membership: `groups $USER`

### PS4 Controller Not Detected
- Verify USB connection: `lsusb | grep Sony`
- Check device creation: `ls -la /dev/input/ps4_controller`
- For Bluetooth issues: `systemctl status bluetooth`
- Try re-pairing the controller

### VESC/LIDAR Not Working (Physical Car)
- Check device connections: `ls -la /dev/sensors/`
- Verify udev rules: `udevadm info -a /dev/ttyACM0`
- Check LIDAR network: `ip addr show enP8p1s0`
- Test LIDAR connectivity: `ping 192.168.0.10`

### Time Sync Issues
- Check timesyncd status: `timedatectl status`
- Verify network connectivity to NTP server
- Restart timesyncd: `sudo systemctl restart systemd-timesyncd`

## Development Notes

- Both playbooks include the `vscode` user setup for VS Code Remote Development extension
- The `dialout` group is only needed for serial port access (VESC motor controller)
- The `input` group provides access to joystick/controller devices
- Network configuration in physical car playbook assumes specific interface name `enP8p1s0`

## Related Documentation

- [Docker Compose Configuration](../docker-compose.yml)
- [PS4 Controller Package](../packages/src/auna_ps4_controller/)
- [Physical Car Package](../packages/src/auna_physical_car/)
- [VESC Driver Configuration](../auna_common/config/auna_physical_car/)
