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
4. In the editor, open **Settings** (gear icon) → **RViz overlay** to toggle axes, shapes, names, and external TF frames, or to adjust axis scale and overlay alpha. Use the same dialog to set frame colors and filter style.

![RViz overlay settings](/frame_editor/etc/img/rviz_overlay_settings.gif "RViz overlay settings")

If the TF tree contains many frames, turn off **Include external TF frames** or use the right TF tree's search with `filter_style:=hide` to draw fewer frames. The overlay republishes the visible set every two seconds. RViz follows frame motion through TF, so moving or dragging a frame does not itself trigger a full republish.

Without the option, `roslaunch frame_editor frame_editor.launch` starts the stock RViz view (`frame_editor.rviz`) with **TF**, shapes on `/frame_editor_marker`, and the interactive marker.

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

