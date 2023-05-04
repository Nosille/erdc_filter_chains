
Creating new filters requires code edits in three places.

1) Create class - place new .cpp file in src/filters folder.

2) Edit `CMakeList.txt` - Add the new file to list of files under `add_library`.  Also add to file to `generate_dynamic_reconfigure_options` if dynamic parameters are used.

3) Edit `pointcloud2_filters_plugins.xml` - Create map between class name and plugin name.

