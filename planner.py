
from mapUtilities import *
from a_star import *

POINT_PLANNER=0; TRAJECTORY_PLANNER=1

class planner:
    def __init__(self, type_, mapName="room"):

        self.type=type_
        self.mapName=mapName

    
    def plan(self, startPose, endPose):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(endPose)
        
        elif self.type==TRAJECTORY_PLANNER:
            self.costMap=None
            self.initTrajectoryPlanner()
            return self.trajectory_planner(startPose, endPose)


    def point_planner(self, endPose):
        return endPose

    def initTrajectoryPlanner(self):

        self.m_utilites = mapManipulator(
            filename_=self.mapName,
            laser_sig=0.55
        )

        self.costMap = self.m_utilites.make_likelihood_field()

        # Treat unknown and occupied map cells as blocked
        raw_map = self.m_utilites.getMap()
        self.costMap[raw_map < 250] = 1.0
        

    def trajectory_planner(self, startPoseCart, endPoseCart):

        # Convert world coordinates into map cells
        startPose = self.m_utilites.position_2_cell(startPoseCart)
        endPose = self.m_utilites.position_2_cell(endPoseCart)

        # Check that start and goal are valid
        height, width = self.costMap.shape

        print("Start world coordinates:", startPoseCart)
        print("Goal world coordinates:", endPoseCart)

        for name, (x, y) in [
            ("Start", startPose),
            ("Goal", endPose)
        ]:

            print(f"{name} pixel coordinates: ({x}, {y})")

            if not (0 <= x < width and 0 <= y < height):
                print(f"{name} is outside the map")
                return []

            print(f"{name} raw pixel: {self.m_utilites.getMap()[y, x]}")
            print(f"{name} obstacle cost: {self.costMap[y, x]:.4f}")

            if self.costMap[y, x] > 0.8:
                print(f"{name} is blocked")
                return []

        # Run A* path planning
        pixel_path = search(
            self.costMap,
            startPose,
            endPose
        )

        # Check whether a complete path was found
        #maybe if not pixel_path or tuple(pixel_path[-1]) != tuple(endPose):
        if not pixel_path or pixel_path[-1] != endPose:
            print("No valid path found")
            return []

        # Convert map cells back into world coordinates
        Path = [
            list(self.m_utilites.cell_2_position(cell))
            for cell in pixel_path
        ]

        return Path




if __name__=="__main__":

    m_utilites=mapManipulator()
    
    map_likelihood=m_utilites.make_likelihood_field()

    # you can use this part of the code to test your 
    # search algorithm regardless of the ros2 hassles
    
