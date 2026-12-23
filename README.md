frame editor rqt-plugin
=========================================

* This repository contains the **frame editor rqt-plugin.**

* Frame-editor helps you **creating and arranging tf-frames.** 

* You can arrange your frames by **copying full poses** or selected positions or orientations **from other existing tf-frames**. Of course you can **manually type-in** your wanted values or even **use an interactive marker within rviz** to arrange your frame.

* Additionally you may **attach a mesh to your frame**. The mesh is also visible within rviz (by published marker topic). The frame-editor provides some basic shapes or you may use your own stl file.

* **Save your configuration and load it** again.

* Most features are **also available via ros services**, if you want to use the functions but not the interface.

* Search filters stay active while you edit frames. Use **Settings** (gear icon) to dim or hide non-matching rows and choose colors for editable and external TF frames.

* An optional RViz view shows axes, shapes, and names for frames visible in the editor. It works alongside the existing interactive marker.
* The **Paths** tab (next to the Frames tab) stores frame routes and Cartesian paths in their own YAML file, draws checked routes in RViz, and lets you preview or publish a path as a trajectory message.

![Paths tab with demo routes and trajectory samples](/frame_editor/etc/img/paths_editor.png "Paths tab")

![The rqt plugin frame_editor](/frame_editor/etc/img/rqt_frame_editor.png "The rqt plugin frame_editor")

* Feature: Moving frames

![Moving Frames](/frame_editor/etc/img/moving_frames.gif "Feature: Moving frames")


* Feature: Add Frames and Change their respective parents

![Parent Frames](/frame_editor/etc/img/parent_frames.gif "Feature: Parent frames")

* Feature: Filter and Delete Frames

![Filter and Delete Frames](/frame_editor/etc/img/filter_delete_frames.gif "Feature: Filter and Delete Frames")


![The rviz view](/frame_editor/etc/img/rviz.png "Using an interactive marker to manipulated a tf-frame")


### Additional features: 
* Group frames: You can group frames by adding a "group" entry in the yaml file or by typing a name in the **Group** field; the field also lists existing groups. Frames with the same "group" entry are grouped.
* Pin frames: An active frame will be pinned by clicking the pin box. That means the selected source_frame will be automatically reselected when the target_frame is selected.
* Search and external frames: The left **Search** stays active when frames are renamed, move between groups, or are updated by ROS services, and when you undo or redo edits. The right TF tree lists external (non-editable) TF frames and has its own search and **Refresh** button. **Settings** saves the filter style (`grey` dims non-matching rows; `hide` hides them), the **Absolute Pose** reference frame, and the colors for editable and external TF frames.
* Measurement tool: Shows the active frame's position and orientation relative to the selected or pinned source frame. It updates as frames move and shows `N/A` when the measurement is unavailable.

### Installation:
#### Clone this repository into your catkin workspace.

``` 
git clone https://github.com/ipa320/rqt_frame_editor_plugin.git
```

#### Update your catkin workspace, e.g.

``` 
catkin build
```

#### Refresh rqt

``` 
rqt --force-discover
```

### Usage:
#### You may just start rqt and select the frame-editor plugin.

``` 
rqt
```

![The rqt plugin frame_editor](/frame_editor/etc/img/rqt_frame_editor_exp.png "The rqt plugin frame_editor with remarks")


#### To be able to use the interactive marker to move frames around you have to add the InteractiveMarkers-plugin to rviz and select the topic '/frame_editor_interactive/update'
* The frame to be manipulated must be selected in the frame-editor.

#### To see the configured shapes you have to add the Marker plugin in rviz and select the topic '/frame_editor_marker'
* Shapes are not published too often and it may take some seconds for your shape to appear. However, appeared once it will be attached to its tf-frame and not lag behind if the frame moves.

#### You can also run it standalone, look into the given launch file. 

``` 
roslaunch frame_editor frame_editor.launch
```

#### Optional: RViz view that follows the frame list

The `rviz_follow_rows` option makes RViz show axes, shapes, and names for frames visible in the editor, optionally including frames visible in the right TF tree. Filtering changes what RViz draws without changing `/tf` or `/tf_static`, so RViz can still use a hidden parent's transform to draw a visible child. The selected frame's interactive marker stays available even if its row is hidden.

![Frame search filters RViz axes and shapes](/frame_editor/etc/img/rviz_follow_rows.gif "Frame search filters RViz axes and shapes")

Start the editor and the follow-rows RViz preset together:

``` 
roslaunch frame_editor frame_editor.launch rviz_follow_rows:=true filter_style:=hide
``` 

Use `filter_style:=hide` to leave non-matching frames out of the overlay. With `filter_style:=grey`, non-matching rows stay visible but dimmed in the editor, so the search does not remove their frames from the overlay. Add `demo_external_frames:=false` to skip the sample external TF frames. If you have already chosen a filter style in Settings, that saved value is used instead of the launch argument.

The launch file sets `/frame_editor/rviz_follow_rows` and starts RViz with `frame_editor/etc/frame_editor_follow_rows.rviz`. This preset replaces the stock **TF** and shape displays with a **MarkerArray** display on `/frame_editor_visible_markers` and keeps **InteractiveMarkers** on `/frame_editor_interactive/update`.

To configure RViz yourself:
1. Start the Frame Editor with its `rviz_follow_rows` private parameter set to `true` (the launch command above does this).
2. Add a **MarkerArray** display for `/frame_editor_visible_markers` with queue size `1000`.
3. Disable the stock **TF** display and the `/frame_editor_marker` shape display to avoid duplicate visuals. Keep **InteractiveMarkers** on `/frame_editor_interactive/update`.
4. In the editor, open **Settings** (gear icon) → **RViz overlay** to toggle axes, shapes, names, and external TF frames, or to adjust axis scale, path scale, and overlay alpha. **Path scale** changes the thickness and size of path lines, waypoint markers, preview axes, and path labels; `1.0` is the default. Use the same dialog to set frame colors and filter style.

![RViz overlay settings](/frame_editor/etc/img/rviz_overlay_settings.gif "RViz overlay settings")

If the TF tree contains many frames, turn off **Include external TF frames** or use the right TF tree's search with `filter_style:=hide` to draw fewer frames. The overlay republishes the visible set every two seconds. RViz follows frame motion through TF, so moving or dragging a frame does not itself trigger a full republish.

Without the option, `roslaunch frame_editor frame_editor.launch` starts the stock RViz view (`frame_editor.rviz`) with **TF**, shapes on `/frame_editor_marker`, and the interactive marker.

#### Paths and trajectories

The **Paths** tab (next to the Frames tab) edits route files for RViz previews and trajectory messages.

* Paths live in their own YAML file, separate from the Frames document. Use **New**, **Open...**, **Save**, and **Save As...** in the Paths tab to manage it; the file name at the top gets a `*` while it has unsaved changes, and New/Open ask whether to save first. New/Open/Save on the Frames tab never touch the Paths file.
* The launch file takes a `paths_file` argument that loads a paths file at startup. The default, `frame_editor/etc/paths_demo.yaml`, contains six demo paths: four Cartesian curves and two frame routes. The frame routes reference the frames `target1`, `target2`, and `target3`; if those frames are not published in TF, their waypoint rows show `Missing` until they exist. The four Cartesian paths work without extra TF frames.

There are two kinds of paths:

* **Frame paths** (`kind: frames`) are an ordered list of TF frame names plus a total duration in seconds. Create one with **New Frame Path...** and edit it with **Add Frame...**, **Replace Frame...**, **Remove**, **Move Up**, and **Move Down** in the waypoint table (`#`, `Frame`, `Status`). The frame picker suggests `world`, the frames in the editor, and frames visible in the TF tree, and you can also type a name that does not exist yet; its status shows `Missing` until a transform for it appears.
* **Cartesian paths** (`kind: cartesian`) are timed samples with position, orientation, and velocity, all expressed in the axes of a reference frame. Create one with **New Cartesian Trajectory...** and edit samples with **Add Sample...**, **Edit Sample...**, and **Remove Sample** in the sample table (`Time (s)`, `Position (m)`, `Orientation (x,y,z,w)`, `Velocity (m/s)`). Sample times must be strictly increasing; the dialog checks a new sample against its neighbors and leaves the old sample unchanged if the input is invalid. **Change Reference...** switches the reference frame and asks whether to keep the sample numbers as they are or rebase them so the poses stay where they are in world.

Previewing and drawing:

* Check a path's **Show** box to draw it in RViz, each with its own color. Frame paths draw lines between the consecutive resolved waypoints with numbered labels; Cartesian paths draw the full curve, placed where their reference frame is.

![Checked routes drawn in RViz](/frame_editor/etc/img/paths_routes.png "Demo routes and preview triad in RViz")

* **Play** previews the selected path in RViz as a moving axes triad. For Cartesian paths, a yellow arrow shows the sample's feed-forward velocity, and a `Feed-forward: <speed> m/s` readout shows its magnitude. **Pause** holds the current pose, **Stop** clears the preview, and the checkable **Loop** button repeats the path instead of stopping at the end. The preview is visualization only: it publishes no TF frames and does not command the robot. A frame path needs at least two waypoints and a Cartesian path at least two samples; if a waypoint or reference frame is missing, the reason is shown under the buttons instead of starting.

![Path preview moving along a route in RViz](/frame_editor/etc/img/paths_preview.gif "Playing a path preview in RViz")

* Routes and previews go out on the latched topics `/frame_editor_paths` and `/frame_editor_path_preview`. Both shipped RViz presets include enabled **MarkerArray** displays named **Frame editor paths** and **Path preview**. To set up RViz manually, add one **MarkerArray** display per topic with queue size `1000`. The **Path scale** in **Settings** (gear icon) → **RViz overlay** resizes the path lines, waypoint markers, preview axes, and labels.

Publishing a path:

* The **Publish Path** button sends the selected path as a `trajectory_msgs/MultiDOFJointTrajectory` message on the latched topic `/frame_editor/send_path`. Other nodes can trigger the same with the service, e.g. from a terminal:

```
rosservice call /frame_editor/send_path "{name: 'demo_loop'}"
```

* The message uses `world` as `header.frame_id` and carries the path name in `joint_names`, so the message says which path it is. Frame paths are sent with zero velocity; Cartesian paths keep the supplied velocity, rotated into world. The service responds with `success`, `message`, `name`, `kind`, and `topic`.

Importing a ROS trajectory:

* **Import ROS Trajectory...** is a one-shot, typed subscription to `trajectory_msgs/MultiDOFJointTrajectory`. Enter the topic name (blank or invalid names are rejected without subscribing), then either the first message received within five seconds is imported or **Cancel Import** cancels the wait. If nothing arrives, the status line says `No MultiDOFJointTrajectory received on <topic>`.
* The message must have a nonblank `header.frame_id` (used as the reference frame), exactly one joint name (used as the new path name), at least one point, and exactly one transform and one velocity per point, with strictly increasing times. On success the path is appended to the current document, selected, and checked; if it is already loaded with that name, the name gets a ` (2)`-style suffix.

A minimal valid paths file:

```
version: 1
paths:
  - name: Inspect frames
    kind: frames
    duration_s: 6.0
    waypoints: [frame1, frame_axis, frame_sphere]
  - name: Inspect curve
    kind: cartesian
    reference_frame: world
    samples:
      - {time_s: 0.0, position: [0.0, 0.0, 0.0], orientation: [0.0, 0.0, 0.0, 1.0], velocity: [0.0, 0.5, 0.0]}
      - {time_s: 1.0, position: [0.0, 0.5, 0.0], orientation: [0.0, 0.0, 0.0, 1.0], velocity: [1.0, 0.5, 0.0]}
      - {time_s: 3.0, position: [2.0, 1.5, 0.0], orientation: [0.0, 0.0, 0.0, 1.0], velocity: [1.0, 0.0, 0.0]}
```

Validation is strict, so the file is rejected (with the failing path or sample named) when any rule breaks: `version` must be the integer `1`, each path and sample must use exactly the fields listed above, orientations are four numbers in x, y, z, w order (normalized to unit length, zero is rejected), positions and velocities are three finite numbers, frame names are nonempty strings without whitespace, sample times are nonnegative and strictly increasing, and path names must be unique.

#### A headless version is available through this launch file:

```
roslaunch frame_editor frame_editor_headless.launch
```

### Known issues: 
#### Starting the plugin twice 
When starting the rqt plugin twice, you will receive a long error message with these last lines: 

``` 
  [...] 
  File "/opt/ros/indigo/lib/python2.7/dist-packages/rospy/service.py", line 116, in register 
    raise ServiceException(err) 
ServiceException: service [/align_frame] already registered 
``` 

* Note that rqt automatically starts in the last configuration, so **the plugin may already be running, possibly minimized**. You can check the "Running" entry in the header menu to see whether the plugin is already active. 
* Hidden plugins can be recovered by rightclicking in the empty space and selecting the plugin (so far only called "Form") 
* Closing and starting the plugin doesn't seem to work, so: 
* The best way is to restart rqt.  
* If the plugin is not found in rqt, try 'rqt --force-discover' to make rqt search for new plugins 
* You can reset your rqt configuration, try 'rqt --clear-config' to make rqt reset saved configurations

#### Cannot use the interactive marker when its behind a semitransparent mesh.
Rviz is not giving your mouse event to the interactive marker. Disable the marker plugin and the you can touch the interactive marker.

### Acknowledgements:

Updates from 2024 on (including ROS2 port) are part of RIG (Robotics Institute Germany) project.

| Logo | Project | Runtime |
|------|---------|---------|
| <img src="/frame_editor/etc/img/RIG.jpg" alt="RIG" width="50"/> | <a href="https://robotics-institute-germany.de/">Robotics Institute Germany</a> | 01.07.2024 – 30.06.2028 |
| <img src="http://www.project-leanautomation.eu/fileadmin/img/LIAALogo/Logo_LIAA.png" alt="LIAA" width="100"/> | <a href="http://www.project-leanautomation.eu/">Lean Automation (LIAA)</a><br/>Grant: 608604 | 02.09.2013 – 31.08.2017 |
| <img src="http://www.project-leanautomation.eu/typo3temp/pics/b3ba71db31.jpg" alt="European Commission" width="100"/> | European Commission | — |

