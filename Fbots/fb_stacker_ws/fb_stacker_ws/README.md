


# **AMR_V2 - Map Creation and Setup Guide**

### Enter Workspace
cd bopt_v2_ws/
. install/setup.bash


## **1. Creating a New Map**

### **Step 1: Launch Navigation and SLAM**
1. **Comment out** the localization launch from `amr_bringup`.
2. **Reboot** the robot.
3. Run the following command to start navigation:
   ```bash
   ros2 launch nav2_bringup navigation_launch.py use_sim_time:=False
   ```
4. Start SLAM Toolbox:
   ```bash
   ros2 launch slam_toolbox online_async_launch.py use_sim_time:=False
   ```
5. Save the generated map:
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/map_name
   ```

---

## **2. Editing the Map in Layout Designer**
1. **Download** the saved map from the AMR to the System Manager.
2. **Copy** the map to the `/map` directory of the **Layout Designer**.
3. Open the map in Layout Designer and:
   - **Rotate** and **set origin**.
   - **Crop** the map as needed.
   - **Save** the edited map to `/Saved_Layout`.
   - **Export** the final map.
4. **Copy the updated map** back into the robot at:
   ```bash
   /src/byd_bopt_navigation2/map/
   ```

---

## **3. Updating Robot Configuration**
1. **Modify** the map location in `amr_bringup.sh` to reference the newly copied map.
2. **Uncomment** the localization launch.
3. **Reboot** the robot.
4. **Set the initial pose** and drive the robot a little until localization is complete.

---

## **4. Adding Stations**
1. **Navigate** to the desired station with the robot.
2. **Mark** the location with the pallet loaded.

---

## **5. Machine Credentials Verification**
### **Step 1: Verify and Update Machine Credentials**
1. Open the **User.db** file.
2. In the `machine` table, verify:
   - **Username**
   - **IP Address**
3. If values are correct, no action is needed.
4. If incorrect, update the username and IP address.

---

## **6. Setting Up and Running the Current Pose Fetch Workspace**
### **Step 2: Workspace Setup**
1. **Create a workspace** on the connected machine.
2. Inside the workspace, create a folder named `src`.
3. Copy the `current_pose_fetch` folder into `amr_ws/src`, then build:
   ```bash
   cd amr_ws
   colcon build
   ```

4. Copy the `current_pose_fetch` folder from Layout Designer and place it inside the `src` folder of the workspace.
5. **Build the workspace** inside the machine:
   ```bash
   cd ~/workspace_name
   colcon build
   ```

---

## **7. Verifying the Command and Workspace in `current_pose_sub.py`**
### **Step 3: Check `current_pose_sub.py`**
1. Open `current_pose_sub.py`.
2. In the **listener callback function**, verify:
   - The command given in the script variable.
   - The **Domain ID** of the machine.
   - The name of the newly created workspace.

---

## **8. Removing Password Requirement for SSH into the Robot**
### **Step 4: Configure SSH Key Authentication**
Run the following commands on the System Manager:

```bash
ssh-keygen -t rsa -b 4096
ssh-copy-id username@robot_ip
```

---

## **9. Marking Locations**
- Drive the robot to the desired station with the **pallet loaded**.
- Mark the location in the system.

---

## **10. Easy Dock Adjustment**
- Adjust the docking positions as required for optimal alignment.
```

