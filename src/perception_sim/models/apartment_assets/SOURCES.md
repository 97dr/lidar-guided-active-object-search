# Apartment mesh assets

The textured Collada meshes and PNG maps come from the [AWS RoboMaker Small House World models](https://github.com/aws-robotics/aws-robomaker-small-house-world/tree/ros1/models). The upstream [MIT license](https://github.com/aws-robotics/aws-robomaker-small-house-world/blob/ros1/LICENSE) is reproduced in [LICENSE-AWS.txt](LICENSE-AWS.txt). Copyright 2019 Amazon.com, Inc. or its affiliates.

The source archive was the upstream `ros1` snapshot with SHA-256 `ace334bf672d283f6cb6788f0c78343bd7d71d1e9d52628a2c343fc85eca276d`. Upstream model directories have the prefix `aws_robomaker_residential_`.

| Local asset | Upstream model |
| --- | --- |
| sofa | Sofa_01 |
| coffee_table | BalconyTable_01 |
| kitchen | KitchenCabinet_01 |
| breakfast_bar | ReadingDesk_01 |
| refrigerator | Refrigerator_01 |
| dining_table | KitchenTable_01 |
| dining_chair (four instances) | ChairA_01 |
| tv_stand | TVCabinet_01 |
| television | TV_01 |
| rug | Carpet_01 |
| oak_floor | FloorB_01 |

The visual DAEs retain their relative texture paths and embedded material references. Oversized carpet and refrigerator PNG maps were reduced to a maximum dimension of 1024 pixels. The enhanced world sets scale, placement, and collision geometry. The AWS world, model plugins, launch files, and upstream collision meshes are outside the runtime asset set.
