

class World:

    def __init__(self, brick, gravity, radius, dt, transformation_matrix = None):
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
        self.transformation_matrix = transformation_matrix
        self.vel_x = 0.0
        
     

    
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

        if z<=0.0:
            z = 0.0
            self.vel_z = 0.0

        self.brick = (x,y,z)

    def drop_n_slide(self):
        """
        Drop and slide the brick along the platform radius
        """
        import numpy as np
 
        x,y,z = self.brick
 
        translation = self.transformation_matrix[0:3, 3]
        rotation = self.transformation_matrix[:3, :3]
 
        theta = np.arccos((np.trace(rotation) - 1) / 2)
 
        if self.transformation_matrix is None or translation[2] >= 0.3:                 
            self.vel_z+=self.gravity*self.dt
            z+= (self.vel_z**2)/(2*self.gravity)
            
            self.brick = (x,y,z)

            return
 
        if theta > 0.1: #platform tilting
            self.vel_x += self.gravity*(np.sin(theta)**2)*self.dt
            self.vel_z += self.gravity*np.sin(theta)*np.cos(theta)*self.dt
 
            x+=(self.vel_x**2)/(2*self.gravity*(np.sin(theta)**2))
            z+=(self.vel_z**2)/(2*self.gravity*np.sin(theta)*np.cos(theta))
 
            if np.linalg.norm(translation) >= self.radius:
                self.vel_x = 0.0
                self.vel_z = self.gravity*self.dt
 
                if z<=0.0:                   
                    z = 0.0
                    self.vel_z = 0.0
 
        self.brick = (x,y,z)

            
           
            


           
           
           
           
     
       

