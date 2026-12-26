from fullflow import (
    Component,
    Network,
    State,
)


class Draining(Component):
    """Mass that goes away at a mass flow. This is what a fluid system would work out."""

    def __init__(
        self,
        name: str,
        network: Network,
        mass: State,
        mass_flow: State,
    ):
        self.setup()

    @property
    def dynamics(self):
        return [(self.mass, -1.0 * self.mass_flow.value)]
