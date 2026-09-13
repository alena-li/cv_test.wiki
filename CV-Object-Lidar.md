# Meet `cv_object_lidar.cpp`: turning “I see a buoy” into “the buoy is over there”

The camera is good at recognizing things: “That looks like a red buoy.” LiDAR measures points in the world: “Something is this far away.” This file brings those two observations together, estimates object locations, remembers recently seen objects, and sends the results to other parts of the boat's software.

Think of it as a translator with a notebook. It translates camera detections into real-world positions, then checks its notebook before declaring that every new picture contains a brand-new buoy.

## 1. A quick tour of the neighborhood

Everything below lives under `src/perception/`:

| Folder | What it is for |
| --- | --- |
| `uma_perception/` | The main perception code: camera detection, camera/LiDAR matching, visualization, audio, configuration, and supporting utilities. |
| `uma_perception_external_interface/msg/` | Shared message definitions: the forms perception fills out for the rest of the system. |
| `uma_perception_internal_interface/msg/` | Internal messages for point indices and segments. They are not the main input/output of this file. |
| `lslidar_driver/` and `lslidar_msgs/` | A LiDAR driver and its messages. This C++ file currently defaults to the **Velodyne** topic instead. |

Inside `uma_perception/`, these are the most useful landmarks:

| File or folder | Why you would open it |
| --- | --- |
| [`cv_object_detector.py`](cv_object_detector.py) | Recognizes objects in camera images with a YOLO model and produces labeled rectangles. |
| [`cv_object_lidar.cpp`](cv_object_lidar.cpp) | Matches those rectangles to LiDAR points and manages the resulting objects. Our main character. |
| [`cv_object_lidar.h`](../../include/uma_perception/camera_object_detector/cv_object_lidar.h) | Declares the class, its helper functions, and the information it remembers. |
| [`ransac.cpp`](ransac.cpp) | Estimates the direction a flat surface faces, used for task targets and posters. |
| [`object_visualizer.cpp`](../object_visualizer.cpp) | Reads detected objects and creates markers for visualization. |
| [`launch/`](../../launch/) | Starts groups of programs and supplies sensor transforms. |
| [`cfg/`](../../cfg/) and [`calibrations/`](../../calibrations/) | Camera and sensor configuration/calibration material. |
| [`CMakeLists.txt`](../../CMakeLists.txt) | Builds this C++ file into the executable named `camera_object_lidar`. |

There is also an older Python implementation under `src/cv_object_lidar_old/`, plus old messages and launch instructions. Treat these as historical context. In particular, the neighboring README's `roscore`/`rosrun` instructions are ROS 1 instructions; this C++ implementation uses ROS 2.

## 2. Just enough vocabulary to get comfortable

**ROS 2** lets separate programs exchange messages. A **node** is one of those programs; a **topic** is a named channel. A publisher sends messages, a subscriber receives them, and a **callback** is a function that runs when the relevant messages arrive.

A **bounding box** is a rectangle around an object in an image. Here, `x` and `y` locate its top-left corner, and `w` and `h` give its width and height, all in pixels. `bb` in a variable name means “bounding box.”

A **point cloud** is a collection of 3D measurements. Imagine sprinkling dots onto everything the LiDAR can see. The dots have locations, but they do not arrive labeled “buoy” or “dock.”

A **coordinate frame** describes where zero is and which way the axes point. “Two meters ahead” means something different from the camera's viewpoint than from a fixed map. A **transform**, supplied by ROS's **TF** system, translates between those viewpoints. A message's **header** carries its timestamp and frame name.

For projection, the code expects camera-style axes: `x` to the right, `y` down, and `z` forward. Here, **depth** means forward distance (`z`); **distance** usually means the straight-line distance from the camera to the point. Those are close for something straight ahead, but different for something off to the side.

## 3. The whole trip, before we zoom in

```text
Camera images → Python detector → labeled boxes ─┐
Camera information → calibration ────────────────┼→ cv_object_lidar.cpp
LiDAR → 3D point cloud ──────────────────────────┘          │
TF → relationships between sensor and map frames ─────────┤
                                                         ↓
                              Match dots to boxes → estimate positions
                                                         ↓
                                      update remembered objects
                                                         ↓
                                              /detected_objects
```

The C++ node does **not** run the image recognition model or receive the camera image itself. The Python detector handles that earlier and publishes the boxes, labels, colors, poster numbers, and confidence scores.

The default connections, set in `main()`, are:

| Direction | Topic | Contents |
| --- | --- | --- |
| In | `/camera/camera_info` | Camera calibration, image dimensions, timestamp, and frame. |
| In | `/velodyne/velodyne_points` | LiDAR point cloud. |
| In | `/cv/detected_objects` | The Python detector's list of image detections. |
| Out | `/detected_objects` | Lists of remembered buoys, boats, lights, and docks. |
| Out | `/debug/points_in_bb` | LiDAR points that fell inside image boxes. |

The Python detector also publishes `/cv/boxes`, an image with rectangles drawn on it. That is useful for checking what the camera thinks it sees.

## 4. Following one callback through the file

### First, get everyone into roughly the same moment

`main()` starts ROS, creates `CVObjectLidar`, and lets ROS process incoming messages. The constructor sets up publishers, subscribers, and a TF listener.

The three inputs use an **approximate-time synchronizer** with a queue size of 10. It pairs messages with nearby timestamps and calls `callback()` with the matched set. This matters because combining yesterday's photograph with today's LiDAR scan would make a rather confused boat. Even smaller timing differences matter when the boat moves.

If one input is missing or cannot be matched, receiving the other two alone will not run this callback. The subscription settings also matter: camera information and LiDAR use sensor-data QoS, while detections use the default profile. **QoS** means message delivery settings; incompatible settings can prevent communication.

### Next, move LiDAR points into the camera's viewpoint

`callback()` saves the three messages and updates `CAMERA_MODEL` from the camera information.

It asks TF for the transform from the LiDAR frame into the camera-info frame at the detection timestamp. It then transforms the whole cloud. If this lookup or transformation fails, the callback logs a warning and returns without publishing its normal output.

The sensor's position and rotation matter here. A slightly wrong calibration can make the correct LiDAR dots land beside the correct image box.

### Project the 3D dots onto the image

`project_3d_to_pixel()` answers: “Where would this 3D point appear in the camera picture?”

It uses four camera calibration values: `fx` and `fy` describe image scaling, while `cx` and `cy` describe the image's calibrated center. The actual calculation is short:

```text
image x = fx × (3D x / depth) + cx
image y = fy × (3D y / depth) + cy
```

Dividing by depth explains why faraway objects look smaller. There is no need to memorize the formula; remember that calibration and depth decide where the dot lands.

The function skips invalid coordinates and points behind the camera. It builds two matching lists: `cam_points` holds 3D points, and `pixels` holds their image positions. Entry 12 in one list belongs to entry 12 in the other. Preserve that pairing when editing this function.

An explicit image-edge check is commented out. The later box checks still select points by their projected positions. This helper also does not apply lens-distortion correction, so the calibration and the image used for detection need to agree. The Python detector currently reads `/camera/image_raw`.

### Give each box its dots

For each detection, `callback()` checks which projected pixels fall inside its rectangle. Their 3D counterparts become `points_in_bb`.

If there are no points, that detection is skipped: the camera has an opinion, but this code has no depth evidence to place it.

These selected points are also collected for the debug cloud **before** object-specific rejection. A point in `/debug/points_in_bb` therefore does not prove that an object was accepted. Overlapping boxes can also contribute the same point more than once.

### Estimate a sensible location

Most handlers call `get_location()`. A box can contain dots on the object and on the background behind it. This helper tries to reduce that background influence:

1. Sort the depths and take the middle value, called the **median**.
2. Keep points no farther forward than `median depth + 0.25 meters`.
3. Take the middle value separately for `x`, `y`, and `z` from the retained points.

For depths `4.9, 5.0, 5.1, 5.2, 12.0`, the median is `5.1`, so the distant `12.0` point gets dropped. The result is a representative position, not a perfect measurement of the object's physical center.

Two details are easy to miss: this filter removes points that are **too far**, but keeps closer points; and the final location uses medians, even though a comment calls it a “centroid.” It is not an arithmetic average. For an even-sized list, the code uses the upper middle entry.

## 5. Different objects get different treatment

The `switch` inside `callback()` determines which handlers actually run. A function existing in the file does not mean it is enabled.

| Camera label | Current behavior |
| --- | --- |
| `TYPE_CYLINDER` | Calls `handle_cylinder_buoy()`. |
| `TYPE_SSPHERE` | Calls `handle_sphere_buoy()`. |
| `TYPE_LSPHERE` | Has support inside the sphere handler, but no callback case; currently falls into the unknown-object warning. |
| `TYPE_SKEEBALL`, `TYPE_WATERBLAST` | Call `handle_boat()`. |
| `TYPE_FPOSTER` | Calls `handle_poster()` to build docking locations. |
| `TYPE_BPOSTER` | Reaches the poster handler, which immediately returns. |
| `TYPE_DOCK` | Handler call is commented out. |
| `TYPE_FLOATING_LIGHT`, `TYPE_DOCK_LIGHT` | Handler calls are commented out. |

**Cylinder buoys:** the image height-to-width ratio must end up between 1.5 and 2.5, inclusive. The estimated location must be within 15 meters. The code calculates physical dimensions, but its additional physical-size rejection is commented out. It converts red/green camera colors into cylinder-message colors and sends the object to `map_object()`.

**Sphere buoys:** the height-to-width ratio must be strictly between 0.60 and 4, distance must be at most 15 meters, and estimated physical width must be strictly between 0.2 and 0.5 meters. Despite the variable name `pixel_width`, that last measurement is in meters, calculated from image width and depth. Accepted objects go to `map_object()`.

**Task boats:** the plus and triangle target labels arrive as skeeball and waterblast types from the Python detector. `handle_boat()` requires at least three points and a distance of at most 15 meters. It estimates a position and uses RANSAC to estimate the target surface's facing direction, then stores a boat with the corresponding subtype.

**RANSAC, without the math lecture:** imagine trying to lay a flat sheet through a messy collection of dots. The helper tries random sets of three points, then counts how many other dots sit close to that sheet. It keeps the best candidate. Here it tries up to 1,000 samples and counts points within 0.01 meters. The resulting **normal** is an arrow sticking out of the sheet. The handler flips that arrow when needed so it faces toward the observing camera. This is an estimate of a visible surface's direction, not a measurement of boat motion.

**Numbered posters:** `handle_poster()` estimates the poster's position and facing direction, then places a proposed docking point 1.524 meters outward along that direction. It converts the point and direction into map coordinates and groups docking locations in `dock_map`, using facing direction and sign number. Some updates favor observations containing more LiDAR points. This is a separate path from the ordinary object notebook, and several details need care before extending it; see the pitfalls below. It does not apply the buoy handlers' 15-meter cutoff.

**Lights and direct dock detections:** there is unfinished code for attaching lights near docking locations and for recording a dock. These handlers are currently disabled. Poster detections can still produce dock output.

## 6. The notebook: recognizing something we already saw

`map_object()` first converts an object's center into the `map` frame. It tries the observation timestamp, waiting up to 0.1 seconds; if that fails, it tries the latest available transform. If both fail, the observation is skipped. A latest-transform fallback keeps processing possible, but may give a less accurate position while the boat moves.

Directions are rotated into the map frame without translation. An arrow saying “face this way” needs turning, not moving.

The header declares two related tables:

| Table | Plain-language meaning |
| --- | --- |
| `obj_map[type][subtype]` | “Which IDs belong to this kind of object?” |
| `info_map[id]` | “What do we know about this particular ID?” |

For an observation, the code checks existing objects with the **same type and subtype**. The first one less than 1 meter away is treated as the same object. This is a simple proximity check, not a sophisticated tracker.

When a match is found, its last-seen time is refreshed. Its center is updated if the new observation distance is less than twice the stored distance. A higher confidence score replaces the stored confidence and subtype. Color, front direction, and stored distance are not refreshed on this path. Since the search already requires the same subtype, that subtype assignment does not resolve a changed classification.

Color is **not** part of the match check. Nearby red and green buoys of the same type/subtype can be merged. The search also takes the first qualifying match rather than finding the nearest one.

Without a match, the code stores a new `ObjectInfo` and assigns the next integer ID.

`remove_objects()` runs before output is assembled from this notebook. It removes objects unseen for more than five seconds from both tables, with one exception: yellow sphere buoys are kept. Docks use their separate table and do not get this expiry treatment.

Expiry happens during callbacks, not on an independent timer. If inputs stop arriving, cleanup and publication stop too. The timekeeping uses a steady clock—elapsed real time since this node started—rather than the timestamps inside a recorded sensor message.

## 7. What gets sent out

At the end of the callback, the code builds `/detected_objects` from its remembered objects, plus the separate dock table. Consumers include the reasoning code, navigation costmaps, and the object visualizer.

This is a remembered collection, not just the detections in the newest image. An ordinary buoy can remain in the output during a brief missed detection until it expires.

`cur_time` is milliseconds since this node started. An object's `time_detected` records when it was last observed, also as milliseconds since startup. It is not a date or the object's age.

The message definitions in [`uma_perception_external_interface/msg/`](../../../uma_perception_external_interface/msg/) describe all available fields. The C++ publisher only fills some of them. For example, it sets sphere centers, colors, IDs, confidence, and last-seen times, but does not populate sphere `type` or dimensions.

## 8. Things worth knowing before your first edit

These are observations from reading the source, not fixes made by this guide. They help explain surprising behavior and give future work a starting point.

| Area | What to watch for |
| --- | --- |
| Frame labels | The cloud is transformed into the camera-info frame, but `get_location()` and the debug cloud use the detection header. Those frame names must agree. Poster handling also hardcodes `camera`. |
| Published frame | Ordinary centers are converted into `map`, but the output header is copied from the camera detection. Its frame label can therefore disagree with the coordinates. The visualizer explicitly uses `map`, which can hide this mismatch. |
| Sparse points | The debug loop reads four `temp` entries even when only one to three points were selected. With debug logging enabled, this can access past the vector's end. |
| Poster plane fitting | Unlike the boat handler, the poster handler does not check for at least three points. RANSAC throws for fewer than three, and there is no local catch. A cloud with no usable plane can also return a zero normal; callers do not validate success. |
| Dock output | Sphere, cylinder, light, and boat output lists are cleared each callback, but `detected_objects.docks` is not. Appending docks repeatedly can grow the outgoing list with repeated entries. |
| Dock direction | `update_dock_fd()` averages docking-location **positions** into `front_direction`. That is not averaging their facing arrows, and can affect later direction comparisons. |
| Dock position and failed TF | Poster-created docks do not get their center assigned. The disabled dock handler computes a transformed center but never stores it. Some dock/poster TF failures log a warning and continue, so default values may enter the dock data. |
| Poster distance bookkeeping | One distance calculation uses image pixels and an as-yet-untransformed default point. Different dock branches use different replacement rules. Review the units and initialization before trusting those comparisons. |
| Disabled light code | Pending lights are stored, but the suggested later matching is only a comment. If there are no docking locations, the stored transformed point has not been filled. Enabling the call alone will not finish the feature. |
| Small message fields | Buoy IDs and docking `num_points` use `uint8`, which only holds 0–255. Growing IDs or larger point counts can wrap when stored in those fields. |
| Misleading knobs | `FORGET_TIMER_LENGTH` is declared, but expiry uses a separate hardcoded `5000` inside `remove_objects()`. `DUPLICATE_ANGLE_TOLERANCE` is also unused. Changing either declaration currently does not change those behaviors. |

## 9. Where to start when you are assigned a change

| “I need to…” | Start here |
| --- | --- |
| Understand overall execution | Read `main()`, the constructor, then `callback()`. Read helpers as the callback reaches them. |
| Change which camera labels exist | Check `cv_object_detector.py`, `CVObjects.msg`, and the callback's `switch` together. Model class order must match the Python label list. |
| Adjust buoy rejection | Look in the relevant buoy handler. Check whether a threshold is pixels, meters, or a ratio. |
| Improve estimated locations | Look at box point selection and `get_location()`. Check sensor alignment before adjusting the filtering. |
| Change merging or forgetting | Read `map_object()`, `remove_objects()`, and `ObjectInfo` in the header. Keep both ID tables consistent. |
| Work on docking | Read `handle_poster()`, `update_dock_fd()`, `DockingLocation.msg`, and the dock pitfalls above together. |
| Add output information | Update message assembly near the end of `callback()` and check the message definition and consumers. Storing a field internally does not automatically publish it. |
| Change sensor topics | Check `main()` defaults and launch remappings. |

An effective first exercise is to follow one small red sphere buoy all the way through: Python box → synchronized callback → projected points → sphere checks → map transform → existing or new ID → published sphere entry. Once that trip makes sense, the rest of the file becomes much less mysterious.

## 10. A practical way to check your future changes

Use the team's configured ROS 2 environment. From the repository root, a typical build and direct run are:

```bash
colcon build --packages-up-to uma_perception
source install/setup.bash
ros2 run uma_perception camera_object_lidar --ros-args --log-level debug
```

The source command above is for Bash; use `install/setup.zsh` in Zsh. The executable is named `camera_object_lidar`, even though its source is `cv_object_lidar.cpp` and its constructor names the node `cv_object_lidar`. Launch files can override the node name.

Running this executable alone does not start the sensors, Python detector, or TF providers. [`camera_object_lidar.launch`](../../launch/camera_object_lidar.launch) groups the detector, mapping/visualization launch, and static sensor transforms. [`perception_sensors.launch.py`](../../launch/perception_sensors.launch.py) starts sensor-side components separately. A TF connection onward to `map` is also required. The Python detector currently has an absolute model path under `/home/uma/UMA/UMARepo/`, so a different checkout location needs attention.

For a first investigation, these commands show whether the input channels exist and what the node publishes:

```bash
ros2 topic list
ros2 topic hz /velodyne/velodyne_points
ros2 topic hz /camera/camera_info
ros2 topic hz /cv/detected_objects
ros2 topic echo /detected_objects
```

Run each `hz` command separately and stop it with Ctrl-C when done. Receiving messages is only the first check; their timestamps, frames, and QoS still need to work together.

| Symptom | Follow the evidence here |
| --- | --- |
| No “Synchronized callback triggered” log | Check all three inputs, timestamps, topic names, and delivery settings. |
| Callback runs but returns early | Read TF warnings and inspect the frame names in the sensor headers. |
| Camera box is present, but there is no object | Inspect `/debug/points_in_bb`, then handler rejection logs. Also check whether that object type is enabled. |
| Objects appear in the wrong place | Check calibration, frame labels, and timing before tuning duplicate distance. |
| Two nearby objects become one | Inspect the same-type/subtype, under-1-meter merge rule. |
| An object stays around | Check the five-second delay, yellow-buoy exception, separate dock storage, and whether callbacks are still running. |

For a behavior change, replay suitable recorded sensor data or use the team's test setup and watch both the image boxes and the 3D output. Include the case you changed and a nearby edge case: sparse points, two close buoys, an object beyond the cutoff, or a temporary missed detection. Be aware of the sparse-point debug issue above when enabling debug logs.

The commands here are starting points based on the repository's build and launch files; they were not run as part of this documentation change.
