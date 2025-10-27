

class World:

    def __init__(self, brick, gravity, radius, dt, height, theta, base_coordinates = []):
        """
        Initialize the world.

        Args:
        brick - The (x,y,z) location of the brick
        gravity - the acceleration due to gravity in m/s^2
        radius - the radius of the platform
        dt - timestep in seconds of the physics simulation
        forward_vector - the robot forward direction

        """

        self.brick = brick       
        self.gravity = gravity
        self.radius = radius
        self.dt = dt
        self.vel_z = 0.0
        self.height = height
        self.vel_x = 0.0
        self.theta = theta
        self.base_coordinates = base_coordinates

        
     

    
    def brick(self):
        """
        Get the brick's location.

        Return:
            (x,y,z) location of the brick
        """
        return(self.brick)

    
    def brick(self, location):
        """
        Set the brick's location.

        Args:
           location - the (x,y,z) location of the brick
        """
        self.brick = location
        return self.brick

    def drop(self):
        """
        Update the brick's location by having it fall in gravity for one timestep.
        """
      
        x,y,z = self.brick
        z += 0.5*self.gravity*self.dt**2        
        self.vel_z+=self.gravity*self.dt

        if z<=0.4:
            z = 0.3
            self.vel_z = 0.0

        self.brick = (x,y,z)

    def drop_n_slide(self):
        """
        Drop and slide the brick along the platform radius
        and keep it attached to the platform after landing.
        """
        import numpy as np
     
        x, y, z = self.brick
    
        # Normal fall before contact
        if self.base_coordinates[0] is not None and self.base_coordinates[1] is not None and (z - self.height) > 0.5 and self.theta == 0.0:                 
            self.vel_z += self.gravity * self.dt
            z += self.vel_z * self.dt 
                
            if z <= self.height:
                z = self.height + 0.3
                self.vel_z = 0.0
                
            x = self.base_coordinates[0]            
            y = self.base_coordinates[1]
            self.brick = (x, y, z)
            return
    
        # Platform tilting / sliding
        if self.theta > 0.1:  # platform tilting
            self.vel_x += self.gravity * (np.sin(self.theta) ** 2) * self.dt
            self.vel_z += self.gravity * np.sin(self.theta) * np.cos(self.theta) * self.dt
    
            x += (self.vel_x ** 2) / (2 * self.gravity * (np.sin(self.theta) ** 2))
            z += (self.vel_z ** 2) / (2 * self.gravity * np.sin(self.theta) * np.cos(self.theta))
    
            # Stop when it slides off
            if (((self.base_coordinates[0] - x)**2) + ((self.base_coordinates[1] - y)**2))>= self.radius:
                self.vel_x = 0.0
                self.vel_z = self.gravity * self.dt
                if z <= 0.4:
                    z = 0.3
                    self.vel_z = 0.0
                self.brick = (x, y, z)
            return
############################## Begin_Citation [8]  ###############################
        # After landing — stick to the moving platform
        if abs(z - self.height) <= 0.4:
            if self.base_coordinates[0] is not None and self.base_coordinates[1] is not None:
                # Follow the platform as it moves
                x = self.base_coordinates[0]
                y = self.base_coordinates[1]
                z = self.height + 0.1
                self.brick = (x, y, z)
############################## End_Citation [8]  ###############################
            
           
            


           
           
           
           
     
       

