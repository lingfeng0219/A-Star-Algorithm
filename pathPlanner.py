# The main path planning function. Additional functions, classes, 
# variables, libraries, etc. can be added to the file, but this
# function must always be defined with these arguments and must 
# return an array ('list') of coordinates (col,row).
#DO NOT EDIT THIS FUNCTION DECLARATION
def do_a_star(grid, start, end, display_message):
    #EDIT ANYTHING BELOW HERE
    
    # A* is used because it combines the known path cost and the estimated remaining cost, 
    # so the search is guided toward promising nodes.
  
    # A node is represented by a grid coordinate (col,row).
    # g(n) is the lowest path cost from the start node to node n found so far.
    # h(n) is the Euclidean distance from node n to the goal.
    # f(n) = g(n) + h(n) is the estimated total cost of a solution path via n.
    
    # Design choices:
    
    # - open_set stores discovered nodes that are waiting to be expanded. 
    #   This represents the current search frontier.
    # - open_lookup is used alongside open_set to speed up membership checks.
    #   Without it, the code would need to repeatedly scan open_set to check 
    #   whether a node has already been added, which would increase execution time.
    # - closed_set stores nodes that have already been expanded.
    #   This prevents the same node from being processed repeatedly and reduces
    #   unnecessary work during the search.
    # - came_from stores parent links so that, once the goal is reached, the
    #   final path can be reconstructed by tracing nodes backward from the goal
    #   to the start.
    # - g_score stores the best path cost found so far for each discovered node.
    #   This ensures a node is only updated when a cheaper path to it is found.
    # - f_score stores the estimated total cost for each discovered node.
    #   This allows the algorithm to compare candidate nodes and choose the one
    #   that currently appears most promising.
    
    # Search procedure:
    # 1. Validate the grid, start and goal locations.
    # 2. Initialise the open set with the start node.
    # 3. Repeatedly select the node in open_set with the smallest f(n).
    # 4. If that node is the goal, reconstruct and return the path.
    # 5. Otherwise, expand its four valid neighbours.
    # 6. For each neighbour, compute a tentative cost: tentative_g = g(current) + 1
    #    If this is better than the previously recorded cost, update the neighbour's parent link and cost values.
    # 7. Continue until the goal is found or no valid nodes remain.
    
    # Basic validation: return an empty list if the grid is missing or invalid
    if grid is None or len(grid) == 0 or len(grid[0]) == 0:
        display_message("Empty grid provided")
        return []

    # Get the size of the grid
    COL = len(grid)
    ROW = len(grid[0])

    # Extract start and goal coordinates once to avoid repeated tuple unpacking
    sx, sy = start
    ex, ey = end

    # Check that the start coordinate is inside the grid bounds
    if sx < 0 or sx >= COL or sy < 0 or sy >= ROW:
        display_message("Start is outside the grid")
        return []

    # Check that the goal coordinate is inside the grid bounds
    if ex < 0 or ex >= COL or ey < 0 or ey >= ROW:
        display_message("End is outside the grid")
        return []

    # Check that both start and goal are placed on traversable cells
    # grid value 1 means free space, 0 means obstacle
    if grid[sx][sy] != 1 or grid[ex][ey] != 1:
        display_message("Start or end is inside an obstacle")
        return []

    # If the start and goal are the same cell, the path is trivial
    if start == end:
        return [start]

    # No imports are used, so square root is computed with **0.5
    def heuristic(cell):
        c, r = cell
        dc = c - ex
        dr = r - ey
        return (dc * dc + dr * dr) ** 0.5

    # Reconstruct the final path by following parent pointers backward
    # from the goal to the start, then reversing the result.
    def reconstruct_path(current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
    # Send the path points back to the gui to be displayed
    #FUNCTION MUST ALWAYS RETURN A LIST OF (col,row) COORDINATES
        return path

    # Open structures:
    # open_set keeps nodes available for future expansion
    # open_lookup provides faster O(1)-style membership checking
    open_set = [start]
    open_lookup = {start}

    # closed_set stores nodes that have already been expanded
    closed_set = set()
    
    came_from = {}          # maps node -> previous node on best path
    g_score = {start: 0}    # best known g(n)
    f_score = {start: heuristic(start)}  # f(start) = 0 + h(start)

    # Select and remove the node in open_set with the minimum f(n).
    # Tie-break rule: when f(n) is equal, choose the node with smaller h(n).
    # This gives a slight bias toward the goal without changing the A* structure.
    def pop_best_open():
        best_index = 0
        best_node = open_set[0]
        best_f = f_score[best_node]

        bc, br = best_node
        best_h = ((bc - ex) * (bc - ex) + (br - ey) * (br - ey)) ** 0.5

        for i in range(1, len(open_set)):
            node = open_set[i]
            fn = f_score[node]

            if fn < best_f:
                best_index = i
                best_node = node
                best_f = fn

                nc, nr = node
                best_h = ((nc - ex) * (nc - ex) + (nr - ey) * (nr - ey)) ** 0.5

            elif fn == best_f:
                nc, nr = node
                hn = ((nc - ex) * (nc - ex) + (nr - ey) * (nr - ey)) ** 0.5

                if hn < best_h:
                    best_index = i
                    best_node = node
                    best_h = hn

        # Remove the chosen node from both open structures
        open_set.pop(best_index)
        open_lookup.remove(best_node)
        return best_node

    # Main A* search loop
    while open_set:
        current = pop_best_open()

        # If the goal has been selected, reconstruct and return the full path
        if current == end:
            display_message("The destination cell is found")
            return reconstruct_path(current)
        

        # Mark the current node as expanded
        closed_set.add(current)

        # Current exact path cost
        current_g = g_score[current]
        c, r = current

        # 4-connected neighbours only: right, left, down, up
        neighbours = ((c + 1, r), (c - 1, r), (c, r + 1), (c, r - 1))

        for nb in neighbours:
            nc, nr = nb

            # Skip neighbour if it is outside the grid
            if nc < 0 or nc >= COL or nr < 0 or nr >= ROW:
                continue

            # Skip neighbour if it is an obstacle
            if grid[nc][nr] != 1:
                continue

            # Skip neighbour if it has already been expanded
            if nb in closed_set:
                continue

            # tentative g = g(current) + step_cost (1)
            tentative_g = current_g + 1

            # Update the neighbour only if a better path has been found
            if tentative_g < g_score.get(nb, float("inf")):
                came_from[nb] = current
                g_score[nb] = tentative_g
                f_score[nb] = tentative_g + ((nc - ex) * (nc - ex) + (nr - ey) * (nr - ey)) ** 0.5

                # Add the node to the frontier if it is not already present.
                # open_lookup makes this check faster than scanning open_set directly.
                if nb not in open_lookup:
                    open_set.append(nb)
                    open_lookup.add(nb)

    # If the open set becomes empty, there is no valid path to the goal
    display_message("No valid path found", "WARN")
    return []

#end of file