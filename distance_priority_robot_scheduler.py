import heapq

MAX_T      = 300
MAX_LAUNCH = 80


def manhattan(x, y):
    return abs(x) + abs(y)


def astar(sx, sy, launch_t, W, H, forbidden):
    if sx == 0 and sy == 0:
        return [(0, 0, launch_t)]

    heap = [(manhattan(sx, sy), 0, sx, sy, launch_t, ((sx, sy, launch_t),))]
    visited = {}
    DIRS = ((1,0), (-1,0), (0,1), (0,-1))

    while heap:
        f, g, x, y, t, path = heapq.heappop(heap)
        if visited.get((x, y, t), MAX_T + 1) <= g:
            continue
        visited[(x, y, t)] = g
        if t > MAX_T:
            continue
        if x == 0 and y == 0:
            return list(path)
        for dx, dy in DIRS:
            nx, ny, nt = x + dx, y + dy, t + 1
            if not (0 <= nx < W and 0 <= ny < H): #checkin bounds
                continue
            if nt > MAX_T: #checks if time exceeds max time
                continue
            if visited.get((nx, ny, nt), MAX_T + 1) <= g + 1: #check if already visited with a better or equal g
                continue
            if (nx, ny, nt) in forbidden: #check if next position and time is forbidden
                continue
            if (x, y, nt) in forbidden and (nx, ny, t) in forbidden: #check if waiting in place is forbidden
                continue
            ng = g + 1 #cost to move to next cell
            heapq.heappush(heap, (ng + manhattan(nx, ny), ng, nx, ny, nt, path + ((nx, ny, nt),))) #push next state to heap

    return None

def path_to_forbidden(path):
    f = set(path)
    lx, ly, lt = path[-1]
    f.add((lx, ly, lt + 1))
    return f


def solve(robots, W, H):
    robots.sort(key=lambda r: manhattan(r['src'][0], r['src'][1])) #sort robots by distance to destination (0, 0)
    planned   = []
    forbidden = set()

    for rb in robots:
        sx, sy = rb['src']
        path = None
        for lt in range(MAX_LAUNCH + 1): 
            candidate = astar(sx, sy, lt, W, H, forbidden)
            if candidate is None:
                continue
            arr    = candidate[-1][2] 
            gap_ok = all(abs(arr - p[-1][2]) >= 2 for p in planned) #check if current arrival time and all previously planned arrival times have a gap of at least 2
            if gap_ok: 
                path = candidate
                break
        if path is None:
            print("ERROR: Robot {} could not be planned.".format(rb['id']))
            return None
        rb['launch'] = path[0][2]
        rb['path']   = path
        planned.append(path)
        forbidden |= path_to_forbidden(path) #add the path of the current robot to the forbidden 

    return robots


def print_output(robots, W, H):
    print("GRID {} {}".format(W, H))
    print()
    for rb in robots:
        path_str = " ".join("({},{})".format(x, y) for x, y, t in rb['path'])
        print("R{}".format(rb['id']))
        print("{}".format(rb['launch']))
        print(path_str)
        print()


def main():
    W = int(input("Grid width  (X): "))
    H = int(input("Grid height (Y): "))
    n = int(input("Number of robots: "))
    print()

    robots = []
    taken  = set()
    for i in range(n):
        while True:
            x, y = map(int, input("  Robot {} — x y: ".format(i + 1)).split())
            if not (0 <= x < W and 0 <= y < H):
                print("  Out of bounds."); continue
            if x == 0 and y == 0:
                print("  Cannot start at destination."); continue
            if (x, y) in taken:
                print("  Already taken."); continue
            break
        taken.add((x, y))
        robots.append({'id': i + 1, 'src': (x, y), 'launch': 0, 'path': []})

    result = solve(robots, W, H)
    if result is None:
        return

    print()
    print_output(result, W, H)

main()
















