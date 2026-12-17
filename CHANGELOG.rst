^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ffmpeg_image_transport_tools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.2 (2026-12-17)
------------------
* test working directory is no longer source dir
* updated links and cleaned up formatting
* removed repos file
* added timestamp feature to uncompress_bag
* fixed wrong message type (had no impact)
* Contributors: Bernd Pfrommer

3.0.1 (2025-08-22)
------------------
* use new workflow with better handling of vcs_url
* automatic file suffix for bag_to_file
* Contributors: Bernd Pfrommer

3.0.0 (2025-08-08)
------------------
* use head_ref for workflow
* added ffmpeg_encoder_decoder to repos file
* added gitignore for tests and updated README
* added uncompress_bag and tests
* adapt to decoder api changes
* switch to black python formatting
* more documentation, better logging
* be able to compare different size images
* keep recording time stamps for flushing
* dont create emtpy history file
* added quality test/decoding
* added compress_bag and fixed some bugs
* Contributors: Bernd Pfrommer

2.1.2 (2025-05-26)
------------------
* avoid ament_target_dependencies
* Contributors: Bernd Pfrommer

2.1.1 (2025-03-17)
------------------
* use encoder/decoder instead of transport
* fixed README status badges
* Contributors: Bernd Pfrommer

2.1.0 (2025-03-15)
------------------
* fixed README status badges
* Contributors: Bernd Pfrommer

2.0.0 (2025-03-15)
------------------
* fix build issues on rolling
* Contributors: Bernd Pfrommer

1.2.0 (2024-04-15)
------------------
* initial release of ROS2 package
* Contributors: Bernd Pfrommer
