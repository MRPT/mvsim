.. mvsim documentation master file, created by
   sphinx-quickstart on Sat May 30 11:36:10 2020.
   You can adapt this file completely to your liking, but it should at least
   contain the root `toctree` directive.

MVSim: a lightweight MultiVehicle Simulator
=============================================

.. toctree::
   :maxdepth: 3
   :hidden:

   Home <self>
   install
   first-steps
   architecture
   world
   vehicles
   sensors
   demo_worlds
   teleoperation
   ros2_control
   dynamic_worlds
   simulation_control
   runtime_objects
   video_recording
   mvsim-cli
   mvsim_node
   mvsim-pid-tuner
   mvsim-dataset-gen
   mvsim-bake-light
   mvsim-urdf2xml
   physics
   extending
   bibliography
   C++ API <_static/html/modules.html#http://>

.. (JLBC note: Do not remove the #http:// above, it's the only way I found to allow that link to be included in the TOC).


Lightweight, realistic dynamical simulator for 2D ("2.5D") vehicles and robots.
It is tailored to analysis of vehicle dynamics, wheel-ground contact forces, and
accurate simulation of typical robot sensors.

.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted playsinline style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim-montage_v3.mp4" type="video/mp4">
     </video>
   </div>

|

- **Vehicles**: differential drive and skid steer robots, holonomic robots with mecanum or
  omni wheels, Ackermann cars with mechanical differentials, trucks and tractors with
  trailers, optional chassis suspension.
- **Sensors**: 2D and 3D LiDARs (including RGB-colored Ouster Rev8), RGB and depth cameras,
  IMU, and GNSS.
- **Worlds**: warehouses, homes, greenhouses, cities and off-road terrain, with elevation maps,
  animated human actors, lights and shadows, all defined in XML files.
- **Interfaces**: interactive GUI or headless mode, ROS 2 (including ``ros2_control``),
  C++ and Python APIs, and ZMQ.

This project includes C++ and Python libraries, the standalone CLI application ``mvsim``,
and ROS 1 and ROS 2 nodes, and it is licensed under the permissive 3-clause BSD License.

If you use MVSim in your work, feel free of citing 
`the MVSim SoftwareX paper <https://www.sciencedirect.com/science/article/pii/S2352711023001395>`_ 
(or the `ArXiV preprint <https://arxiv.org/abs/2302.11033>`_): 

.. dropdown:: Citation in BibTex format

    .. code-block:: bibtex
    
     @article{blanco2023mvsim,
      title = {MultiVehicle Simulator (MVSim): Lightweight dynamics simulator for multiagents and mobile robotics research},
      journal = {SoftwareX},
      volume = {23},
      pages = {101443},
      year = {2023},
      issn = {2352-7110},
      doi = {https://doi.org/10.1016/j.softx.2023.101443},
      url = {https://www.sciencedirect.com/science/article/pii/S2352711023001395},
      author = {José-Luis Blanco-Claraco and Borys Tymchenko and Francisco José Mañas-Alvarez and Fernando Cañadas-Aránega and Ángel López-Gázquez and José Carlos Moreno}
     }


.. card:: :octicon:`download` Installing
    :link: installing
    :link-type: ref

    How to install or build from sources

.. card:: :octicon:`mortar-board` First steps
    :link: first-steps
    :link-type: ref

    Launch your first simulations and play around...

.. card:: :octicon:`gear` World XML format specifications
    :link: world-definition-docs
    :link-type: ref

    All the details about how to design simulated worlds and robots


Documentation credits:

   - Borys Tymchenko `@spsancti <https://github.com/spsancti>`_
   - Jose Luis Blanco Claraco `@jlblancoc <https://github.com/jlblancoc>`_


.. card:: :octicon:`mark-github` GitHub repository
    :link: https://github.com/MRPT/mvsim

    Link to the main Git repository

