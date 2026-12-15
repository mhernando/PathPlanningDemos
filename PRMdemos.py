import pygame
from PRMbase import *
from maps  import *

''' change the following values to see how the algorithm works'''
map_size = (1000, 600)
num_objects = 200
init = (50,100)
goal = (850,500)
samples_per_step = 100   #nodes added to the roadmap each time "+" is pressed


def redraw(map, prm, path = None):
    '''draws the map, the roadmap and (if any) the solution path'''
    map.draw()
    prm.draw(map.canvas)
    if path: prm.draw_path(path, map.canvas)
    map.draw_init_and_goal(init,goal)
    map.show_text("Nodes: %d" % len(prm.vertices))
    pygame.display.update()

def reloadMap(map, prm, rects):
    '''loads a new set of obstacles. The roadmap is no longer valid'''
    map.loadMap(rects, [init,goal])
    prm.clear()
    redraw(map, prm)

def solve(map, prm):
    '''query phase: init and goal are connected temporarily to the roadmap and A* searches'''
    path = prm.query(init, goal, map)
    if path: print("SOLUTION FOUND with %d nodes in the roadmap" % len(prm.vertices))
    else: print("NO SOLUTION in the current roadmap: add more nodes (+)")
    return path


def path_length(path):
    if not path: return 0
    return sum(p2distance(p1,p2) for p1,p2 in zip(path[:-1],path[1:]))

#####################PRM BASIC (incremental, used by main_prm)######################
class PRM:
    '''Basic PRM. It is a multi-query planner, so both phases are independent:
    1) learning phase (iterate): random samples are added until the roadmap has num_nodes.
       Each new node is connected to its closest nodes (radius, max_connections)
    2) query phase (query): init and goal are connected temporarily to the roadmap and
       A* searches the path. The same roadmap is used for any number of queries'''
    multi_query = True   #False (e.g. Lazy PRM): the roadmap is rebuilt for every query

    def __init__(self, map, num_nodes = 500,
                 radius = prm_proximity_radius, max_connections = prm_num_connections):
        self.map = map
        self.num_nodes = num_nodes
        self.roadmap = PRMBase(radius, max_connections)
        self.iterations = 0     #number of random samples (valid or not)

    def roadmap_complete(self):
        return len(self.roadmap.vertices) >= self.num_nodes

    def iterate(self, max_iter):
        '''performs at most max_iter samples of the learning phase.
        Returns True when the roadmap is complete'''
        for i in range(max_iter):
            if self.roadmap_complete(): return True
            self.iterations += 1
            self.roadmap.addVertex(self.map.random_sample(), self.map, self.map.canvas)
        return self.roadmap_complete()

    def query(self, init, goal):
        return self.roadmap.query(init, goal, self.map)

    def draw(self, path = None):
        '''draws the whole roadmap and the path (the map must be drawn before)'''
        self.roadmap.draw(self.map.canvas)
        if path: self.roadmap.draw_path(path, self.map.canvas)


menu = '''
PRM PLANNER DEMOS - Miguel Hernando
Press any key to start:
0 - Display Menu
+ or SPACE - Add {0} nodes to the roadmap (learning phase)
S - Solve: connect init/goal and search with A* (query phase)
C - Clear the roadmap
7 - Load a Random map
8 - Load Map 1
9 - Load Map 2
A - Load Map without solution
'''.format(samples_per_step)

if __name__ == '__main__':
    pygame.init()
    map = BaseMap(*map_size)
    map.loadMap(map1, [init,goal])
    prm = PRMBase()
    path = None

    map.draw()
    map.draw_init_and_goal(init,goal)
    pygame_print_text(map.canvas, (100,80), menu, 20)
    pygame.display.update()

    while(True):
        key = pygame_wait_for_key()
        if key == pygame.QUIT: break
        if key == pygame.K_0:
            pygame_print_text(map.canvas, (100,80), menu, 20)
            continue
        if key in (pygame.K_PLUS, pygame.K_KP_PLUS, pygame.K_SPACE):
            prm.populate(map, samples_per_step)
            path = None
        elif key == pygame.K_s:
            path = solve(map, prm)
        elif key == pygame.K_c:
            prm.clear()
            path = None
        elif key == pygame.K_7:
            map.createRandomMap(num_objects, [init,goal])
            prm.clear()
            path = None
        elif key == pygame.K_8:
            reloadMap(map, prm, map1)
            path = None
        elif key == pygame.K_9:
            reloadMap(map, prm, map2)
            path = None
        elif key == pygame.K_a:
            reloadMap(map, prm, map3)
            path = None
        redraw(map, prm, path)

    pygame.quit()
