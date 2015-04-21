# How to reproduce the issue :

1. set the environment variable YARP_CLOCK to “/clock”
1. lunch     > yarpserver in one terminal
1. launch   > gazebo --verbose -s libgazebo_yarp_clock.so
1. in gazebo, insert the “icub” model
1. delete the model

Below, the last gazebo server log messages you should see in the terminal :

> *** GazeboYarpIMU closing ***  
> Closing Server Inertial...

=> Gazebo time in the Client is then freezed  
=> you can still run (in another terminal) the clock plugin rpc interface (`> yarp roc /clock/rpc`) :  
* pauseSimulation, continueSimulation, stepSimulation, resetSimulation have no effect on the simulator
* getSimulationTime, getStepSize still return respective gazebo parameters (returns always the same freezed gazebo time)  

# Debugging environment :

* build (for Xcode) yarp, icub-main, codyco-superbuild, gazebo-yarp-plugins to the latest master versions
* update environment variables for Xcode build paths
* launch Xcode from terminal for inheriting the set environment variables
* open YARP (_YARP.xcodeproj_) and GazeboYarpPlugins (_GazeboYarpPlugins.xcodeproj_) projects in Xcode (1 different window each)
* proceed with steps 1 to 3 of previous section (run yarpserver and gazebo)
* in Xcode, attach to the new running processes (go to menu **“Debug” —> “Attach to process”** and select the process by name or PID) :  
    - YARP => process “yarpserver”  
    - GazeboYarpPlugins => process “gzserver”  
* proceed with steps 4 to 5 of previous section
* pause the process “gzserver” in the debugger


# What is happening when YARP and GAZEBO hang during removal of the robot model :

## Closure of SeverInertial blocked…

Pause the execution of **“gzserver”** through GazeboYarpPlugins project interface. We can than see in the Debug navigator of Xcode the backtrace of all the running threads.


    thread 1 is in an infinite loop, closing the IMU. Below, the function call tree :
	=> GazeboYarpIMU::~GazeboYarpIMU()
		=> yarp::dev::PolyDriver::close()
			=> yarp::dev::ServerInertial::close()			——> displays "Closing Server Inertial…\n”,check if IMU object still exists, and in that case calls stop()
				=> yarp::os::Thread::stop()   				——> here, stopping is set to true, call onStop() function from ServerInertial (IMU).
					=> yarp::os::impl::ThreadImpl::close()	——> ThreadImpl holds services and sets semaphores for handling threads (create, run, stop, close)
																——> closing set to true.
						=> yarp::os::impl::ThreadImpl::join(-1)	——> blocking call without timeout
							=> ACE_Thread::join(hid, NULL)		——> hid is the thread ID
								… semwait_signal					——> we stay indefinitely waiting for the thread to be terminated and released (handled through a semaphore)


## thread running ServerInertial…

We can now look for the thread executing the run() method of ServerInertial. For this we can either :
- search for yarp::dev::ServerInertial::run() in the code, set a breakpoint there and identify the respective running thread
- search in the whole threads backtrace theThreadCallbackAdapter address. This leads to the owner (ServerInertial) since ThreadCallbackAdapter calls the owner’s run().
				
We match the thread running yarp::dev::ServerInertial::run() (thread 22 in analysed log). The thread is indefinitely waiting for a semaphore (`semaphore_wait_trap`) :

	yarp::dev::ServerInertial::run()
	{
		…
		while(!isStopping())			<——	break condition is stopping=TRUE.
		{
			…
			// publish on YARP port Measurement data, ROS topic if required
			…
			yarp::os::Time::delay(k)	<——	minimum delay for the polling of stopping (k happens to be 0.01 s). The thread hangs here.
		}
		…
    	}

	yarp::os::Time::delay(k) - - - - >  yarp::os::NetworkClock::delay(double) —> yarp::os::Semaphore::wait() —> semaphore_wait_trap


At this point, we know that :
=> we don’t get back from the delay, an so, never return from `thread->run()`
=> never execute `thread->threadRelease()`
=> don’t release the semaphore blocking the thread 1 (closure of `ServerInertial`)


## YARP Network clock and delay blocked…

In NetworkClock class, delays are handled through semaphores, in a list (class `Waiters`) of pairs (timeout_delay | semaphore). This list is updated periodicaly by `NetworkClock::read(..)`. This function releases semaphores which timed out.
After the Robot model is removed, a breakpoint in this method will never trigger. We then check the normal call tree when not removing the robot model :

	PortCoreInputUnit::run()
		=> ip->beginRead()											(reading carrier specific preamble)
			=> man.readBlock(ip->getReceiver().modifyIncomingData(br),id,os);		[PortCore::readBlock(ConnectionReader& reader, void *id, OutputStream *os)]
				=>result = this->reader->read(reader);						[PortCoreAdapterread(ConnectionReader& reader)]
					=>permanentReadDelegate->read(reader);				[NetworkClock::read]

After the robot is removed, we get stuck in beginRead(), waiting for the next data on from /clock port to arrive.

So we can conclude that the clock data is not published in the /clock port and that this causing the whole setup to hang. Current design does not allow the clock data to be interrupted.

## yarp clock plugin and gazebo…

`GazeboYarpClock::clockUpdate()` is called at onUpdate events of gazebo, for reading gazebo clock and publishing it to /clock port.
A breakpoint in this function will never trigger after the robot model has been removed. Also, the gazebo timing is freezes as `m_world->GetSimTime()` will return always the same value. Actually, gazebo is waiting for the Server Inertial to close (blog with the other model components) before updating his world simulationg clock, which makes sense (“instantaneous removal”).

If we hack the `GazeboYarpClock::clockStep` method for generating artificially a clock into `/clock` port, we unblock YARP and Gazebo and all returns to normal until next model removal.

    void GazeboYarpClock::clockStep(unsigned int step)
    {
        static gazebo::common::Time currentTime = m_world->GetSimTime();
        gazebo::common::Time endTime = currentTime;
        endTime += 0.05; // total wait of 5s
        if (m_clockPort) {
            while(currentTime < endTime)
            {
                yarp::os::Bottle& b = m_clockPort->prepare();
                b.clear();
                b.addInt(currentTime.sec);
                b.addInt(currentTime.nsec);
                m_clockPort->write();
                yarp::os::SystemClock::delaySystem(getStepSize());
                currentTime += getStepSize();
           }
        }

## conclusion…

There is no localised issue with the clock plugin, YARP or gazebo, but a global design issue regarding the time handling between those components.


# Proposed solution :

YARP: yarp should have in its API a service to switch YARP clock from system to network and vice versa whenever necessary. Along with this, it should handle a virtual internal clock, for avoiding glitches during the time source switching.
Gazebo Yarp Clock plugin: we should add a onUpdate behaviour, in case of the removal of a model, to let the plugin trigger the clock source of YARP (system <—> network).
This proposal needs more analysis…

Another solution would be to use the askToStop() instead of stop() in the YARP thread handling, but this would be less robust regarding dependencies between components.
