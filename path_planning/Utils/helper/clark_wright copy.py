import math
import csv
import pandas as pd

with open("turn_cost_matrix.csv", "r") as f:
    reader = csv.reader(f)
    rows = list(reader)

points = [int(x) for x in rows[0][1:]]

cost = pd.DataFrame(
    [[float(x) for x in row[1:]] for row in rows[1:]],
    index=points,
    columns=points
)

tracks = [(points[i], points[i + 1])
          for i in range(0, len(points), 2)]

routes = [[a, b] for a, b in tracks]

def route_cost(route):
    total = 0.0
    for a, b in zip(route[:-1], route[1:]):
        c = float(cost.loc[a, b])
        if not math.isfinite(c):
            return math.inf
        total += c
    return total

def join_options(r1, r2):
    options = []
    for a in (r1, r1[::-1]):
        for b in (r2, r2[::-1]):
            merged = a + b
            if math.isfinite(route_cost(merged)):
                options.append(merged)
    return options

while len(routes) > 1:
    best_saving = -math.inf
    best_merge = None
    best_pair = None

    for i in range(len(routes)):
        for j in range(i + 1, len(routes)):
            r1, r2 = routes[i], routes[j]

            for merged in join_options(r1, r2):
                depot = points[0]

                def depot_cost(r):
                    return (
                        float(cost.loc[depot, r[0]])
                        + route_cost(r)
                        + float(cost.loc[r[-1], depot])
                    )

                old = depot_cost(r1) + depot_cost(r2)
                new = depot_cost(merged)
                saving = old - new

                if math.isfinite(saving) and saving > best_saving:
                    best_saving = saving
                    best_merge = merged
                    best_pair = (i, j)

    if best_merge is None:
        print("No further feasible merge.")
        break

    i, j = best_pair
    routes.pop(j)
    routes.pop(i)
    routes.append(best_merge)

# Print final connected points and their costs
for k, route in enumerate(routes, 1):
    print(f"\nRoute {k}: {' -> '.join(map(str, route))}")
    print("Connections:")

    for a, b in zip(route[:-1], route[1:]):
        print(f"{a} -> {b} : {cost.loc[a, b]:.2f}")

    print(f"Total cost: {route_cost(route):.2f}")