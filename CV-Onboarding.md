# Welcome to CV Onboarding!
## What does the computer vision team do?

The computer vision subteam acts as the "eyes" of the boat; we work on detecting objects around the obstacle course such as buoys, docks, and lights as well as training our CV model to accurately identify what each object is.
Last year, we worked on a file called cv_object_lidar.cpp, which builds the foundation of how the boat uses its camera and LiDAR to navigate the course by mapping objects it encounters throughout the course. For a more in-depth explanation: see this presentation [here](https://docs.google.com/presentation/d/1yhabzgPfOlCKtUlx330wr7UQ04OYSrHy-8M8UyAyzOg/edit?usp=sharing) and [here](https://docs.google.com/presentation/d/1PnoI858CiH-izBomkXJBa71-TBWiMXfgaMWbDG1mK3Q/edit?usp=sharing). 

# CV Onboarding Tutorial

**_If we want to keep the aliens theme:_** Recently, aliens have begun appearing in nearby lakes and ponds! We must find them before they cause trouble.

![black alien](https://www.clker.com/cliparts/H/D/m/X/J/g/black-alien.svg)

<img width="414" height="233" alt="Screenshot 2026-04-14 at 8 39 28 PM" src="https://github.com/user-attachments/assets/aa3cddeb-2cb8-4c15-8c48-02ea6d671d1e" />

### Your task today:

In our CV Onboarding dataset on Roboflow, we don't have any data on aliens (black buoys).
You will need to extract new data through the rosbags and label the images with aliens (black buoys), then train the model to detect the aliens. 

The sections below cover:

   1. Extract images from rosbags

   2. Label Images on Roboflow

   3. Train and test the model


**Note:** This tutorial assumes you have completed the ROS2 tutorial.

## Extracting Images from rosbags

### What is a rosbag?

* A rosbag subscribes to a ros **topic** (camera) and stores data.

* In ros, **nodes** perform actions such as reading sensor data and exchanging messages to each other through ros topics. 

* One topic we use a lot is /camera/image_raw, which is a topic that publishes raw images from our camera.

* Ros bags record and store messages that are transmitted over ros topics.

You can access the rosbags [here](https://www.dropbox.com/scl/fo/12mb8058xdeo0j6e67jgy/AJyrqTZEiNzl3wTNdhtyfrY?rlkey=q02oakfsmek6gqxqjxymhseee&e=2&st=ytg34ats&dl=0) through the 2024-25 or 2025-26 folder and going to Data Bags. The listed file paths below are rosbags that are guaranteed to have black buoys. Feel free to explore other files as well. 

2024-25/Data Bags/saturday-9am (March 8th):
* rosbag2_2025_03_08-15_04_44_0.mcap
* rosbag2_2025_03_08-14_54_45_0.mcap
* rosbag2_2025_03_08-15_28_42_0.mcap
* rosbag2_2025_03_08-15_24_24_0.mcap

2024-25/Data Bags/thursday-3pm (March 6th):
* nav-thruster-flicker
* hesitated-on-speed-return

2024-25/Data Bags/friday-11am (March 7th):
* rosbag2_2025_03_07-16_12_45_0.mcap 
* rosbag2_2025_03_07-16_15_59_0.mcap 


### Commands

**Note:** Basically each command runs in a new terminal tab (make sure to uma_attach in each one and navigate to the correct directory) 

Aim to access at least two (some number) rosbags and label about five (some number) images from each one.

(Create a directory in UMA for bags and one for saved images: in UMA, `mkdir UMABAGS`, `mkdir throttled_images`)

1. Play the rosbag
   ```bash
   ros2 bag play file_name --loop
   ```

2. Depending on your system, open up a visualizer:
   * For Mac: 
      ```bash 
      ros2 run foxglove_bridge foxglove_bridge
      ```
      * Open foxglove in a browser window
      * In the top left corner, select the foxglove logo then “open connection” 

   * For rviz users: 
      ```bash
      rviz
      ```
      * Opens up the visualizer
3. 
   ```bash
   ros2 topic list
   ``` 
   (look for /camera/image_raw)
4. 
   ```bash
   ros2 run topic_tools throttle messages input_topic num_seconds output_topic
   ```
   * `input_topic` is /camera/image_raw
   * `num_seconds` is messages per second
   * `output_topic` is a new topic you create, any name eg /camera/throttled_images
5. 
   ```bash
   ros2 run image_view image_saver --ros-args -r image:=topic
   ```
   * make sure to `cd` into your images directory before running this command

   * `topic` is the output_topic you previously created

   * saving each image, `^C` to stop 	(there’s a lot!) 


## Using Roboflow
### What is Roboflow?
We store our dataset of images on Roboflow. Here is the link to our dataset: [Roboflow Dataset](https://app.roboflow.com/uma-44eqm/projects)

This is where we annotate and store our images, using the thousands of labeled images to train our model.
### How to label:
After extracting images from the rosbags, upload to roboflow and label them by drawing bounding boxes around each object (green buoy, red tall buoy, triangle poster, dock, etc.). Make the boxes as tight as possible! For the posters, only put bounding boxes around the poster, not the entire boat. 

Watch the video below to see a demo of uploading images to Roboflow and labeling. 

[Roboflow Labeling Video](https://drive.google.com/file/d/1axn7RjZcRG1POotJBnYFJs519cUrzY2w/view?usp=sharing)


## Train the model
Go to this Google Colab notebook to train the model and detect the aliens:
[onboarding.ipynb](https://colab.research.google.com/drive/1JPA7GzkIulaGe0azZQx-_84DtW8sZ4DG?usp=sharing#scrollTo=flMFh2TkX_5K)

### Additional Information
Part of our team also worked on training the model using Greatlakes, a GPU cluster (which allows many computational tasks to be run at the same time). This model used our Roboflow dataset and a YOLO11 model, which is an AI model that is designed to look at an image or video once and instantly detect, identify, and track multiple objects within it. You can read the manual for the Greatlakes Model Training [here](https://docs.google.com/document/d/1KZbHK5YB4pNow0YUUihOISeCSZUAjeR_UiYnZ1q_fLw/edit?tab=t.0).

We are exploring the idea for training the model using synthetic data generation, which will be talked about more in depth later on. 