import math
from ortools.sat.python import cp_model


class ClarkWright:
    def __init__(self, cost_matrix, tracks, start_node=1, time_limit=300, scale=100):
        self.cost_matrix = cost_matrix
        self.tracks = tracks
        self.start_node = start_node
        self.time_limit = time_limit
        self.scale = scale

    def optimize(self):
        """Return [[entry, exit], ...], covering each track exactly once.

        Matrix [i][j] is the turn cost from EXIT endpoint i to ENTRY endpoint j.
        """
        tracks = self.tracks
        n = len(tracks)
        if n == 0:
            return []
        matrix = self.cost_matrix
        if len(matrix) != 2*n or any(len(row) != 2*n for row in matrix):
            raise ValueError('Cost matrix must have 2 endpoints per track (2N x 2N).')
        if self.start_node is not None and not 1 <= self.start_node <= 2*n:
            raise ValueError('start_node must be a 1-based endpoint index or None.')
        if n == 1:
            entry = (self.start_node - 1) if self.start_node else 0
            return [[list(tracks[0][entry]), list(tracks[0][1-entry])]]

        model = cp_model.CpModel()
        # State s represents a track entered at endpoint s, exited at s^1.
        states = 2*n
        depot = states
        selected = [model.new_bool_var(f'selected_{s}') for s in range(states)]
        for k in range(n):
            model.add(selected[2*k] + selected[2*k+1] == 1)
        arcs = []
        for s in range(states):
            arcs.append((s, s, selected[s].Not()))

        # Dummy depot closes the otherwise OPEN route; its edges cost zero.
        first = {}
        last = {}
        for s in range(states):
            first[s] = model.new_bool_var(f'first_{s}')
            last[s] = model.new_bool_var(f'last_{s}')
            arcs.extend([(depot, s, first[s]), (s, depot, last[s])])
            model.add_implication(first[s], selected[s])
            model.add_implication(last[s], selected[s])
            if self.start_node is not None and s != self.start_node - 1:
                model.add(first[s] == 0)
        model.add(sum(first.values()) == 1)
        model.add(sum(last.values()) == 1)

        transitions = {}
        for a in range(states):
            for b in range(states):
                if a//2 == b//2:
                    continue
                cost = float(matrix[a ^ 1][b])
                if not math.isfinite(cost):
                    continue
                var = model.new_bool_var(f'edge_{a}_{b}')
                arcs.append((a, b, var))
                transitions[a, b] = var
        model.add_circuit(arcs)
        model.minimize(sum(int(round(float(matrix[a ^ 1][b])*self.scale))*var
                           for (a, b), var in transitions.items()))
        solver = cp_model.CpSolver()
        solver.parameters.max_time_in_seconds = self.time_limit
        solver.parameters.num_search_workers = 8
        status = solver.solve(model)
        if status not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
            raise ValueError('No feasible track route found: ' + solver.StatusName(status) +
                             '. Check skipped-track restrictions and start_node.')
        current = next(s for s in range(states) if solver.value(first[s]))
        route = []
        visited = set()
        while current is not None:
            if current//2 in visited:
                raise RuntimeError('Solver returned a repeated track.')
            visited.add(current//2)
            track = tracks[current//2]
            entry_side = current % 2
            route.append([list(track[entry_side]), list(track[1-entry_side])])
            current = next((b for (a, b), v in transitions.items()
                            if a == current and solver.value(v)), None)
        if len(route) != n:
            raise RuntimeError('Solver route did not cover all tracks.')
        print('=================================')
        print(f'Turn cost = {solver.objective_value / self.scale:.2f} m')
        return route

    # the cost matrix is now passed directly from TurnCostGraph in memory.
