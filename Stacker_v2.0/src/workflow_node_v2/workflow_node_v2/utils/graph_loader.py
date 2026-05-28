import networkx as nx


class GraphLoader:
    """
    Loads and normalizes GraphML waypoint map files.

    Responsibilities:
    - Read .graphml file using NetworkX
    - Convert 'position' fields into numeric (x, y) tuples
    - Handle malformed or missing position fields gracefully
    """

    def __init__(self, graphml_path: str, logger):
        self.graphml_path = graphml_path
        self.logger = logger

    # ----------------------------------------------------------------------
    # Load GraphML
    # ----------------------------------------------------------------------
    def load_graph(self):
        self.logger.info(f"[GraphLoader] Loading GraphML file: {self.graphml_path}")

        try:
            graph = nx.read_graphml(self.graphml_path)
        except Exception as e:
            self.logger.error(
                f"[GraphLoader] ERROR: Failed to load GraphML '{self.graphml_path}' → {e}"
            )
            raise

        self.logger.info(
            f"[GraphLoader] Loaded graph with {graph.number_of_nodes()} nodes "
            f"and {graph.number_of_edges()} edges."
        )

        # Normalize positions
        self._normalize_node_positions(graph)

        self.logger.info("[GraphLoader] GraphML loaded and normalized successfully.")
        return graph

    # ----------------------------------------------------------------------
    # Normalize 'position' attribute for all nodes
    # ----------------------------------------------------------------------
    def _normalize_node_positions(self, graph):
        """
        Converts each node's 'position' attribute (string) into (x, y) float tuple.

        Accepted string formats:
        - "1.0,2.0"
        - "(1.0, 2.0)"
        - "[1.0, 2.0]"
        - "1.0 , 2.0"
        - Extra spaces tolerated
        """

        for node, data in graph.nodes(data=True):
            pos_str = data.get("position")

            if not pos_str:
                # Optional — graph may have nodes without positions
                self.logger.warn(f"[GraphLoader] Node '{node}' has no position attribute.")
                continue

            try:
                cleaned = str(pos_str).strip()

                # Remove brackets, parentheses, and spaces
                cleaned = cleaned.replace("(", "").replace(")", "")
                cleaned = cleaned.replace("[", "").replace("]", "")
                cleaned = cleaned.replace(" ", "")

                # Split into components
                parts = cleaned.split(",")
                parts = [p for p in parts if p]  # remove empty segments

                if len(parts) < 2:
                    raise ValueError("Not enough coordinate components")

                # Convert to float
                x = float(parts[0])
                y = float(parts[1])

                graph.nodes[node]["position"] = (x, y)

            except Exception as e:
                self.logger.warn(
                    f"[GraphLoader] Invalid position format for node '{node}': "
                    f"'{pos_str}' → {e}"
                )
