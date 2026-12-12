import pandas as pd
import math

def cost_matrix(path):
    df = pd.read_csv(path, index_col=0)
    df.index = pd.to_numeric(df.index).astype(int)
    df.columns = pd.to_numeric(df.columns).astype(int)
    n_nodes = len(df)
    return df


def get_turn_cost(cost_matrix, exit_point, entry_point):

    return float(
        cost_matrix.loc[exit_point, entry_point]
    )

