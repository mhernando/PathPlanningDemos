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
    '''query phase: connects init and goal to the roadmap and searches with A*'''
    if init not in prm.vertices and not prm.addVertex(init, map):
        print("Init is not valid: NO SOLUTION")
        return None
    if goal not in prm.vertices and not prm.addVertex(goal, map):
        print("Goal is not valid: NO SOLUTION")
        return None
    path = Astar().solve(init, goal, prm)
    if path: print("SOLUTION FOUND with %d nodes in the roadmap" % len(prm.vertices))
    else: print("NO SOLUTION in the current roadmap: add more nodes (+)")
    return path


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
