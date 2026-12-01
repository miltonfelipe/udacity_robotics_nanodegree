## Project: Search and Sample Return
### Writeup report from Milton FS Santos

---
This project is part of Robotics NanoDegree program of Udacity.
---

**The goals / steps of this project are the following:**  

**Training / Calibration**  

* Download the simulator and take data in "Training Mode"
* Test out the functions in the Jupyter Notebook provided
* Add functions to detect obstacles and samples of interest (golden rocks)
* Fill in the `process_image()` function with the appropriate image processing steps (perspective transform, color threshold etc.) to get from raw images to a map.  The `output_image` you create in this step should demonstrate that your mapping pipeline works.
* Use `moviepy` to process the images in your saved dataset with the `process_image()` function.  Include the video you produce as part of your submission.

**Autonomous Navigation / Mapping**

* Fill in the `perception_step()` function within the `perception.py` script with the appropriate image processing functions to create a map and update `Rover()` data (similar to what you did with `process_image()` in the notebook). 
* Fill in the `decision_step()` function within the `decision.py` script with conditional statements that take into consideration the outputs of the `perception_step()` in deciding how to issue throttle, brake and steering commands. 
* Iterate on your perception and decision function until your rover does a reasonable (need to define metric) job of navigating and mapping.  

[/home/mfsantos/Documents/Robotics/Udacity/beta_rover/]: # (Image References)

[image1]: ./misc/rover_image.jpg
[image2]: ./calibration_images/example_grid1.jpg
[image3]: ./calibration_images/example_rock1.jpg 


---
### Writeup

"Provide a Writeup / README that includes all the rubric points and how you addressed each one. You can submit your writeup as markdown or pdf. Here is a template writeup for this project you can use as a guide and a starting point."
You're reading it!


### Notebook Analysis
"Populate the process_image() function with the appropriate analysis steps to map pixels identifying navigable terrain, obstacles and rock samples into a worldmap. Run process_image() on your test data using the moviepy functions provided to create video output of your result."

![alt text][image1]

### Pipeline (single images)

The used pipeline was created with 9 steps
#### 1) Apply perspective transform
It was used the code from class (steps at lines #68 through #78 in `perception.py`).
    # Define calibration box in source (actual) and destination (desired) coordinates
    # These source and destination points are defined to warp the image
    # to a grid where each 10x10 pixel square represents 1 square meter
    dst_size = 5
    # Set a bottom offset to account for the fact that the bottom of the image 
    # is not the position of the rover but a bit in front of it
    bottom_offset = 6
    source = np.float32([[14, 140], [301 ,140],[200, 96], [118, 96]])
    destination = np.float32([[img.shape[1]/2 - dst_size, img.shape[0] - bottom_offset],
                  [img.shape[1]/2 + dst_size, img.shape[0] - bottom_offset],
                  [img.shape[1]/2 + dst_size, img.shape[0] - 2*dst_size - bottom_offset], 
                  [img.shape[1]/2 - dst_size, img.shape[0] - 2*dst_size - bottom_offset],
                  ])
    warped = perspect_transform(img, source, destination)

#### 2) Apply color threshold to identify navigable terrain/obstacles/rock samples
I used a combination of color thresholds to generate a binary image (thresholding steps at lines #82 through #98 in `perception.py`).
Calling the color_thresh function, the threshold was selected by analyzing the colors of regions to be detected. So, first detect the obstacles by threshold RGB=(100,100,-1), second find rocks and obstacles by threshold RGB=(100,100,80), and third subtracting the obstacles result from rocks and obstacles result.
The terrain could be get by threshold RGB=(160,160,160).
Here's an example of my output for this step.

    notobstacle_sel = color_thresh(img, rgb_thresh= (100,100,-1))
    obstacle_sel = np.zeros(notobstacle_sel.shape)
    obstacle_sel[notobstacle_sel==0]=255

    notrockobstacle_sel = color_thresh(img, rgb_thresh= (100,100,80))                
    rockobstacle_sel = np.zeros(notrockobstacle_sel.shape)
    rockobstacle_sel[notrockobstacle_sel==0]=255

    trock_sel=rockobstacle_sel-obstacle_sel
    rock_sel = np.zeros(trock_sel.shape)
    rock_sel[trock_sel<=0]=0
    rock_sel[trock_sel==255]=255

    terrain_sel = color_thresh(img, rgb_thresh=(160,160,160))
    terrain_sel[terrain_sel==1]=255
    
 ![not obstacle threshold image][obstacle_thresh.jpg]
 ![not rocks and obstacle threshold image][rockobstacle_thresh.jpg]
 ![rocks threshold image][rock_thresh.jpg]
 ![terrain threshold image][terrain_thresh.jpg]

#### 3) Convert map image pixel values to rover-centric coords
Using rover_coords function (steps at lines #105 through #107 in `perception.py`).
    xpix_obs, ypix_obs = rover_coords(obstacle_sel)
    xpix_rok, ypix_rok = rover_coords(rock_sel)
    xpix_ter, ypix_ter = rover_coords(terrain_sel)

#### 4) Convert rover-centric pixel values to world coordinates
Using pix_to_world function (steps at lines #111 through #115 in `perception.py`). Scale=15 was the most suitable value.
    scale = 15
    obstacle_x_world, obstacle_y_world = pix_to_world(xpix_obs, ypix_obs, data.xpos[data.count], data.ypos[data.count], data.yaw[data.count],  data.worldmap.shape[0], scale)   
    rock_x_world, rock_y_world = pix_to_world(xpix_rok, ypix_rok, data.xpos[data.count], data.ypos[data.count], data.yaw[data.count],  data.worldmap.shape[0], scale)      
    navigable_x_world, navigable_y_world = pix_to_world(xpix_ter, ypix_ter, data.xpos[data.count], data.ypos[data.count], data.yaw[data.count],  data.worldmap.shape[0], scale)      

#### 5) Update Rover worldmap
Increase pixels of worldmap  (steps at lines #117 through #119 in `perception.py`) variable each referenced pixel detected on image.
    data.worldmap[obstacle_y_world, obstacle_x_world, 0] += 1                           
    data.worldmap[rock_y_world, rock_x_world, 1] += 1
    data.worldmap[navigable_y_world, navigable_x_world, 2] += 1    
    
#### 6) Create a scaled map for plotting and clean up obs/nav pixels a bit
Saturating values of image  (steps at lines #11 through #27 in `output_images.py`) in order to keep numbers normalized on display range.
    if np.max(data.worldmap[:,:,2]) > 0:
        nav_pix = data.worldmap[:,:,2] > 0
        navigable = data.worldmap[:,:,2] * (255 / np.mean(data.worldmap[nav_pix, 2]))
    else: 
        navigable = data.worldmap[:,:,2]
    if np.max(data.worldmap[:,:,0]) > 0:
        obs_pix = data.worldmap[:,:,0] > 0
        obstacle = data.worldmap[:,:,0] * (255 / np.mean(data.worldmap[obs_pix, 0]))
    else:
        obstacle = data.worldmap[:,:,0]

    likely_nav = navigable >= obstacle
    obstacle[likely_nav] = 0
    plotmap = np.zeros_like(data.worldmap)
    plotmap[:, :, 0] = obstacle
    plotmap[:, :, 2] = navigable
    plotmap = plotmap.clip(0, 255) # Saturate below zero and above 255

#### 7) Overlay obstacle and navigable terrain map with ground truth map
As refernced at line #29 on output_images.py file, it is inserted a terrain map as overlay on the final map by using OpenCV function addWeighted.
    output_image = cv2.addWeighted(plotmap, 1, data.ground_truth, 0.5, 0)


#### 8) Calculate some statistics on the map results
Steps at lines #51 through #65 in `output_images.py`.
    # First get the total number of pixels in the navigable terrain map
    tot_nav_pix = np.float(len((plotmap[:,:,2].nonzero()[0])))
    # Next figure out how many of those correspond to ground truth pixels
    good_nav_pix = np.float(len(((plotmap[:,:,2] > 0) & (data.ground_truth[:,:,1] > 0)).nonzero()[0]))
    # Next find how many do not correspond to ground truth pixels
    bad_nav_pix = np.float(len(((plotmap[:,:,2] > 0) & (data.ground_truth[:,:,1] == 0)).nonzero()[0]))
    # Grab the total number of map pixels
    tot_map_pix = np.float(len((data.ground_truth[:,:,1].nonzero()[0])))
    # Calculate the percentage of ground truth map that has been successfully found
    perc_mapped = round(100*good_nav_pix/tot_map_pix, 1)
    # Calculate the number of good map pixel detections divided by total pixels 
    # found to be navigable terrain
    if tot_nav_pix > 0:
        fidelity = round(100*good_nav_pix/(tot_nav_pix), 1)
    else:
        fidelity = 0
        
#### 9) Plotting the results
Steps at lines #67 through #72 in `output_images.py`.
    # Flip the map for plotting so that the y-axis points upward in the display
    output_image = np.flipud(output_image).astype(np.float32)
    # Add some text about map and rock sample detection results
    cv2.putText(output_image,"Mapped: "+str(perc_mapped)+'%', (0, 35), cv2.FONT_HERSHEY_COMPLEX, 0.3, (255, 255, 255), 1)
    cv2.putText(output_image,"Fidelity: "+str(fidelity)+'%', (0, 50), cv2.FONT_HERSHEY_COMPLEX, 0.3, (255, 255, 255), 1)
    cv2.putText(output_image,"[Milton FS Santos]", (20, 20), 
                cv2.FONT_HERSHEY_COMPLEX, 0.3, (255, 255, 255), 1)




### Autonomous Navigation and Mapping

---

"Fill in the perception_step() (at the bottom of the perception.py script) and decision_step() (in decision.py) functions in the autonomous mapping scripts such that your rover can navigate and map autonomously. Explain how you did this in your writeup and discuss your results."

#### Perception_step() function
The perception_step() function was created following the pipeline of 8 steps. The steps and how I did this task are described below:
##### 1) Define source and destination points for perspective transform
As the reference images were the same of the class, I started using the same parameters of "6.Perspective Transform" class. The parameters worked very well.

    # Define calibration box in source (actual) and destination (desired) coordinates
    # These source and destination points are defined to warp the image
    # to a grid where each 10x10 pixel square represents 1 square meter
    dst_size = 5
    # Set a bottom offset to account for the fact that the bottom of the image 
    # is not the position of the rover but a bit in front of it
    bottom_offset = 6
    source = np.float32([[14, 140], [301 ,140],[200, 96], [118, 96]])
    destination = np.float32([[Rover.img.shape[1]/2 - dst_size, Rover.img.shape[0] - bottom_offset],
                  [Rover.img.shape[1]/2 + dst_size, Rover.img.shape[0] - bottom_offset],
                  [Rover.img.shape[1]/2 + dst_size, Rover.img.shape[0] - 2*dst_size - bottom_offset], 
                  [Rover.img.shape[1]/2 - dst_size, Rover.img.shape[0] - 2*dst_size - bottom_offset],
                  ])
                  
##### 2) Apply perspective transform
Just call the perpect_transform function using source and destination computed last step.

    warped = perspect_transform(Rover.img, source, destination)

##### 3) Apply color threshold to identify navigable terrain/obstacles/rock samples
I used a combination of color thresholds to generate a binary image (thresholding steps at lines #82 through #98 in `perception.py`).
Calling the color_thresh function, the threshold was selected by analyzing the colors of regions to be detected. So, first detect the obstacles by threshold RGB=(100,100,-1), second find rocks and obstacles by threshold RGB=(100,100,80), and third subtracting the obstacles result from rocks and obstacles result.
The terrain could be get by threshold RGB=(160,160,160).
Here's an example of my output for this step.

    notobstacle_sel = color_thresh(Rover.img, rgb_thresh= (100,100,-1))
    obstacle_sel = np.zeros(notobstacle_sel.shape)
    obstacle_sel[notobstacle_sel==0]=255
     
    notrockobstacle_sel = color_thresh(Rover.img, rgb_thresh= (100,100,80))                
    rockobstacle_sel = np.zeros(notrockobstacle_sel.shape)
    rockobstacle_sel[notrockobstacle_sel==0]=255
    
    trock_sel=rockobstacle_sel-obstacle_sel
    rock_sel = np.zeros(trock_sel.shape)
    rock_sel[trock_sel<=0]=0
    rock_sel[trock_sel==255]=255
    
    terrain_sel = color_thresh(Rover.img, rgb_thresh=(160,160,160))
    terrain_sel[terrain_sel==1]=255
    
##### 4) Update Rover.vision_image (this will be displayed on left side of screen)
This step just implement the RGB image on left side of screen to show Red color on obstacles, Green color on Rocks, and Blue color over identified terrain for navigation.
    
    Rover.vision_image[:,:,0] = obstacle_sel
    Rover.vision_image[:,:,1] = rock_sel 
    Rover.vision_image[:,:,2] = terrain_sel       
    
##### 5) Convert map image pixel values to rover-centric coords
Just call the rover_coords function for converting image coordinates into rover coordinates.

    xpix_obs, ypix_obs = rover_coords(obstacle_sel)
    xpix_rok, ypix_rok = rover_coords(rock_sel)
    xpix_ter, ypix_ter = rover_coords(terrain_sel)

##### 6) Convert rover-centric pixel values to world coordinates
Just call the pix_to_world function for converting rover coordinates into world coordinates.

    scale = 10
    obstacle_x_world, obstacle_y_world = pix_to_world(xpix_obs, ypix_obs, Rover.pos[0], Rover.pos[1], Rover.yaw,  Rover.worldmap.shape[0], scale)   
    rock_x_world, rock_y_world = pix_to_world(xpix_rok, ypix_rok, Rover.pos[0], Rover.pos[1], Rover.yaw,  Rover.worldmap.shape[0], scale)
    navigable_x_world, navigable_y_world = pix_to_world(xpix_ter, ypix_ter, Rover.pos[0], Rover.pos[1], Rover.yaw,  Rover.worldmap.shape[0], scale) 

##### 7) Update Rover worldmap (to be displayed on right side of screen)
Increase pixels of worldmap variable each referenced pixel detected on image.
    
    Rover.worldmap[obstacle_y_world, obstacle_x_world, 0] += 1                           
    Rover.worldmap[rock_y_world, rock_x_world, 1] += 1
    Rover.worldmap[navigable_y_world, navigable_x_world, 2] += 1 

##### 8) Convert rover-centric pixel positions to polar coordinates
Just call the to_polar_coord function for converting rover euclidian coordinates into polar coordinates.

    Rover.nav_dists, Rover.nav_angles = to_polar_coords(xpix_ter, ypix_ter)
    
##### Perception_Step function code:    
    def perception_step(Rover):
        # Perform perception steps to update Rover()
        # 1) Define source and destination points for perspective transform
        # Define calibration box in source (actual) and destination (desired) coordinates
        # These source and destination points are defined to warp the image
        # to a grid where each 10x10 pixel square represents 1 square meter
        dst_size = 5
        # Set a bottom offset to account for the fact that the bottom of the image 
        # is not the position of the rover but a bit in front of it
        bottom_offset = 6
        source = np.float32([[14, 140], [301 ,140],[200, 96], [118, 96]])
        destination = np.float32([[Rover.img.shape[1]/2 - dst_size, Rover.img.shape[0] - bottom_offset],
                      [Rover.img.shape[1]/2 + dst_size, Rover.img.shape[0] - bottom_offset],
                      [Rover.img.shape[1]/2 + dst_size, Rover.img.shape[0] - 2*dst_size - bottom_offset], 
                      [Rover.img.shape[1]/2 - dst_size, Rover.img.shape[0] - 2*dst_size - bottom_offset],
                      ])

        # 2) Apply perspective transform
        warped = perspect_transform(Rover.img, source, destination)

        # 3) Apply color threshold to identify navigable terrain/obstacles/rock samples
        notobstacle_sel = color_thresh(Rover.img, rgb_thresh= (100,100,-1))
        obstacle_sel = np.zeros(notobstacle_sel.shape)
        obstacle_sel[notobstacle_sel==0]=255

        notrockobstacle_sel = color_thresh(Rover.img, rgb_thresh= (100,100,80))                
        rockobstacle_sel = np.zeros(notrockobstacle_sel.shape)
        rockobstacle_sel[notrockobstacle_sel==0]=255

        trock_sel=rockobstacle_sel-obstacle_sel
        rock_sel = np.zeros(trock_sel.shape)
        rock_sel[trock_sel<=0]=0
        rock_sel[trock_sel==255]=255

        terrain_sel = color_thresh(Rover.img, rgb_thresh=(160,160,160))
        terrain_sel[terrain_sel==1]=255

        # 4) Update Rover.vision_image (this will be displayed on left side of screen)
        Rover.vision_image[:,:,0] = obstacle_sel
        Rover.vision_image[:,:,1] = rock_sel 
        Rover.vision_image[:,:,2] = terrain_sel                               

        # 5) Convert map image pixel values to rover-centric coords
        xpix_obs, ypix_obs = rover_coords(obstacle_sel)
        xpix_rok, ypix_rok = rover_coords(rock_sel)
        xpix_ter, ypix_ter = rover_coords(terrain_sel)


        # 6) Convert rover-centric pixel values to world coordinates
        scale = 10
        obstacle_x_world, obstacle_y_world = pix_to_world(xpix_obs, ypix_obs, Rover.pos[0], Rover.pos[1], Rover.yaw,  Rover.worldmap.shape[0], scale)   
        rock_x_world, rock_y_world = pix_to_world(xpix_rok, ypix_rok, Rover.pos[0], Rover.pos[1], Rover.yaw,  Rover.worldmap.shape[0], scale)
        navigable_x_world, navigable_y_world = pix_to_world(xpix_ter, ypix_ter, Rover.pos[0], Rover.pos[1], Rover.yaw,  Rover.worldmap.shape[0], scale)                                  

        # 7) Update Rover worldmap (to be displayed on right side of screen)
        Rover.worldmap[obstacle_y_world, obstacle_x_world, 0] += 1                           
        Rover.worldmap[rock_y_world, rock_x_world, 1] += 1
        Rover.worldmap[navigable_y_world, navigable_x_world, 2] += 1                           

        # 8) Convert rover-centric pixel positions to polar coordinates
        # Update Rover pixel distances and angles
        Rover.nav_dists, Rover.nav_angles = to_polar_coords(xpix_ter, ypix_ter)

        return Rover
    
    
    
#### Decision_step() function
The decision_step() function was created following the example given on decision.py file. Two main implementations were changed in this code:

##### Max speed
The max spped is very high to stop if your robot is going straight to a wall. So, based on variable Rover.nav_dists I proposed a way to change the max speed acceptable and make the rover slower for increase time on collision tracks.

    #print("Nav Dists: ", Rover.nav_dists[0])
    if Rover.nav_dists[0]>100:
        Rover.max_vel = 2
    else:
        Rover.max_vel = 1
        Rover.throttle = 0
        if Rover.vel > Rover.max_vel:
            Rover.brake = Rover.brake_set
                
##### Steer direction on Stop
When in Stop mode, the rover must steer based on angles. Analysing the signal of mean of angles, the rover can decide if turn clockwise or counterclockwise.

    if np.mean(Rover.nav_angles) >= 0:
        Rover.steer = 15
    else:
        Rover.steer = -15

##### Decision_Step function code:
    def decision_step(Rover):

        # Implement conditionals to decide what to do given perception data
        # Here you're all set up with some basic functionality but you'll need to
        # improve on this decision tree to do a good job of navigating autonomously!

        # Check if we have vision data to make decisions with
        if Rover.nav_angles is not None:
            # Check for Rover.mode status
            if Rover.mode == 'forward': 
                # Check the extent of navigable terrain        
                if len(Rover.nav_angles) >= Rover.stop_forward:  
                    # If mode is forward, navigable terrain looks good 
                    # and velocity is below max, then throttle 
                    if Rover.vel < Rover.max_vel:
                        # Set throttle value to throttle setting
                        Rover.throttle = Rover.throttle_set
                    else: # Else coast
                        Rover.throttle = 0
                    Rover.brake = 0
                    # Set steering to average angle clipped to the range +/- 15
                    Rover.steer = np.clip(np.mean(Rover.nav_angles * 180/np.pi), -15, 15)
                # If there's a lack of navigable terrain pixels then go to 'stop' mode
                elif len(Rover.nav_angles) < Rover.stop_forward:
                        # Set mode to "stop" and hit the brakes!
                        Rover.throttle = 0
                        # Set brake to stored brake value
                        Rover.brake = Rover.brake_set
                        Rover.steer = 0
                        Rover.mode = 'stop'

                #print("Nav Dists: ", Rover.nav_dists[0])
                #if Rover.nav_dists[0]>100:
                #    Rover.max_vel = 2
                #else:
                #    Rover.max_vel = 1
                #    Rover.throttle = 0
                #    if Rover.vel > Rover.max_vel:
                #        Rover.brake = Rover.brake_set

            # If we're already in "stop" mode then make different decisions
            elif Rover.mode == 'stop':
                # If we're in stop mode but still moving keep braking
                if Rover.vel > 0.2:
                    Rover.throttle = 0
                    Rover.brake = Rover.brake_set
                    Rover.steer = 0
                # If we're not moving (vel < 0.2) then do something else
                elif Rover.vel <= 0.2:
                    # Now we're stopped and we have vision data to see if there's a path forward
                    if len(Rover.nav_angles) < Rover.go_forward:
                        Rover.throttle = 0
                        # Release the brake to allow turning
                        Rover.brake = 0
                        # Turn range is +/- 15 degrees, when stopped the next line will induce 4-wheel turning
                        if np.mean(Rover.nav_angles) >= 0:
                            Rover.steer = 15
                        else:
                            Rover.steer = -15
                        #Rover.steer = -15
                    # If we're stopped but see sufficient navigable terrain in front then go!
                    if len(Rover.nav_angles) >= Rover.go_forward:
                        # Set throttle back to stored value
                        Rover.throttle = Rover.throttle_set
                        # Release the brake
                        Rover.brake = 0
                        # Set steer to mean angle
                        Rover.steer = np.clip(np.mean(Rover.nav_angles * 180/np.pi), -15, 15)
                        Rover.mode = 'forward'
        # Just to make the rover do something 
        # even if no modifications have been made to the code
        else:
            #Rover.throttle = Rover.throttle_set
            Rover.steer = -15

        return Rover    
    

### Discussion

This was a very interesting problem with many important points for paying attention:
1. Color thresholds
2. Warp angles
3. Navigation speed
4. Minimum pipeline for creating video
5. Environment description of tasks
I will discuss about all these items below:

#### 1. Color Thresholds
This first item is the main task of this problem. The student must analyse colors to find the best threshold for identifying the navigation terrain and the obstacles. But, for identifying rocks on the terrain, the student must calculate using the other results. So, the student must create a visualization method for simplifying this task.

#### 2. Warp Angles
This task must be tunned for avoiding collisions on rocks or obstacles. Specially the variable bottom_offset that can determine the available space for turning the rover before a collision.

#### 3. Navigation Speed
The rover have very few ways to control speed (only throttle and break variables). If the autonomous mode increase speed until the limit, the rover could not have enough time to reduce before a wall or rock. So, a good approach is changing top speed depending on available space in front of the rover.

#### 4. Minimum Pipeline for Creating Video
This was a very interesting task for simplifying the code from perception.py and output_images.py files on the minimum code for generating video of map creation.

#### 5. Environment description of tasks
A big challenge was understand the simulation tool and the tasks. I would suggest a video explaining details of simulation tool; sensor and actuators; telemetry; and jupyter notebook for video generation. This would reduce a lot the time spent understanding and making mistakes on several tryouts.

#### Final Thoughts
This interesting project can exercise several knowledge areas and allow students to feel how important tunning and testing are on robotics.

