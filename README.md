# Anaglyph 3D wireframe renderer with inertial tracking

## Team members
Hrithik and Esmée

## Project description
We created a wireframe graphics module as well as a modules for rendering those wireframes in anaglyph 3D, modules for WASD control using a PS/2 keyboard, and a module for mathematics using quaternions. 

## Member contribution
Esmée: driver for MPU-6050, anaglyph module, WASD keyboard modules

Hrithik: 3D transforms, 3D to 2D rendering, numerical integration of sensor for current orientation

## References

- Anaglyph 3D: In writing the anaglyph_3d module, I used the formulas in [this guide]((https://cgvr.cs.uni-bremen.de/teaching/vr_literatur/Rendering%203D%20Anaglyph%20in%20OpenGL.pdf)) for rendering 3D Anaglyph in OpenGL and the projection uses the formulas detailed [here](https://staff.fnwi.uva.nl/r.vandenboomgaard/IPCV20162017/LectureNotes/CV/PinholeCamera/PinholeCamera.html).
- MPU-6050: This module relied heavily on the [mpu6050 datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf). I also skimmed a number of i2c drivers and mpu6050 drivers to write the driver code. I did not note all of the mpu6050 drivers down as I was writing them, but I do remember referencing [this one](https://github.com/rhoblack/stm32_textbook/blob/master/examples/part3/ch14_i2c/i2c_bus_hang_recovery.c). Apologies for the lack of documentation! I also consulted ChatGPT about whether or not i2c pins would need resetting if a driver crashed and asked for resources on how to write something that would reset the pins. It provided [this reference](https://www.totalphase.com/blog/2022/10/clearing-stuck-i2c-bus-using-aardvark-adapter-promira-serial-platform/), which I followed pretty closely. 
- Line drawing: We used [Bresenham's line algorithm](https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm), as described by Wikipedia
- Inverse square root: I adapted the famous [source code from Quake III](en.wikipedia.org/wiki/Fast_inverse_square_root#Overview_of_the_code) for fast approximate inverse square root.
- Quaternion transformations: I relied on various online sources that described specific formulas for quaternion arithmetic, including the following:
    - https://danceswithcode.net/engineeringnotes/quaternions/quaternions.html
    - https://en.wikipedia.org/wiki/Euler%E2%80%93Rodrigues_formula
    - https://faculty.sites.iastate.edu/jia/files/inline-files/quaternion.pdf#page=4

## Self-evaluation
We were able to execute on the plan in our proposal fairly well! We were even able to do a few extra things like writing a script to convert .obj files into `mesh_t` objects! The driver for the mpu took a long time for me (Esmée) to write. It took nearly 4 days! At the end of all of that, I gave Hrithik functions to get the position and orientation vectors that I calculated through intergation using the measured sampling time interval. Unfortunately, the vectors returned were pretty much unusable garbage. Hrithik ended up taking the raw velocity vector instead and integrating them himself using quaternions, which produced a smooth and usable result. 

That was a part of the project where, despite putting in a lot of effort, we were seeing very little progress and it seemed like we might not produce anything worthwhile. So, when Hrithik was able to make everything work and render a cube whose orientation could be controlled by the sensor, it felt like a huge moment!

After that, writing the keyboard and anaglyph modules felt much easier in comparison to writing the sensor driver, and things started to move ahead of schedule. 

I'm really proud of the effort I was able to put into this project, especially into the mpu6050 driver. I feel like I learned a lot and I had a lot of fun along the way! It was especially fun to learn how anaglyph 3D works. It's something I've always thought was really neat, and I'm glad I finally get to know how it works!

## Note on .gitignore
Some files, such as the `i2c` and `twi_driver` modules, have been added to the `.gitignore` file as I was unsure if I had permission from the course to post them.

## Photos
![](AnaglyphCubeDemo.jpeg)