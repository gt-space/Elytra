import numpy as np
from rich.console import Console
from rich.markup import escape
from rich.table import Table


def compare(name, rocketpy, spaceshot):
    """Print two sets of results side by side. Each has a time, and then a value for each label."""

    table = Table(title=name, header_style="bold")
    table.add_column(escape("Time [s]"), justify="right")
    table.add_column("")
    table.add_column("RocketPy", justify="right")
    table.add_column("spaceshot", justify="right")
    table.add_column("Difference", justify="right")

    for time in rocketpy:
        for i, label in enumerate(rocketpy[time]):

            a = np.atleast_1d(rocketpy[time][label])
            b = np.atleast_1d(spaceshot[time][label])

            table.add_row(
                f"{time:g}" if i == 0 else "",
                escape(label),
                "  ".join(f"{value:.5f}" for value in a),
                "  ".join(f"{value:.5f}" for value in b),
                f"{np.linalg.norm(a - b):.1e}",
                end_section=i == len(rocketpy[time]) - 1,
            )

    console = Console()
    console.width = max(console.width, 140)
    console.print(table)
