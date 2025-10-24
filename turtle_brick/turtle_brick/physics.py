

class World:

    def __init__(self, brick, gravity, radius, dt, forward_vector):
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
        self.forward_vector = forward_vector
        
     

    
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

    def slide(self):
       """
       Slide the brick along the platform radius
       """

       x,y,z = self.brick
       self.vel_z+=self.gravity*self.dt*0.3
       x += self.forward_vector[0] * abs(self.vel_z)*self.dt
       y += self.forward_vector[1] * abs(self.vel_z)*self.dt
       z +=  self.vel_z*self.dt
       

       if x>= self.radius or y>=self.radius:
           z += 0.5*self.gravity*self.dt**2        
           self.vel_z+=self.gravity*self.dt
   
           if z<=0.0:
               z = 0.0
               self.vel_z = 0.0
              
       self.brick = (x,y,z)
       
    