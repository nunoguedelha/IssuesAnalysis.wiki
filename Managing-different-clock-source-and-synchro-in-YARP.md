This would be a new requirement for handling properly the insertion, removal and handling of several models by gazebo, while the simulation timing is being paused or resumed.

***

we should have an independent YARP server instance for each robot model inserted in the simulated world
for removing a model, gazebo should :
* freeze the simulation time, affecting every element in the world including every yard server instance
* switch the clock of the YARP instance (instance linked to the model targeted for deletion) to system clock
* remove the robot (respective yarp server instance could then be stopped)
* unfreeze the simulation time.
