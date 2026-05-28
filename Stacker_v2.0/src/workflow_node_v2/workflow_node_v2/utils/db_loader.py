import os
import sqlite3
import pandas as pd
import traceback


class DBLoader:
    """
    DBLoader loads essential robot configuration & docking information
    from SQLite database.

    It returns:
        - left_easy_dock_dict
        - right_easy_dock_dict
        - dock_location_dict
        - dock_station_end_line_dict
        - station_level_dict

    All dictionaries are structured as:
        dict[name] = [x, y, z, w]
    or level information in case of station_level_dict.
    """

    def __init__(self, db_path: str, logger):
        self.db_path = db_path
        self.logger = logger

        if not os.path.isfile(self.db_path):
            raise FileNotFoundError(f"Database file not found: {self.db_path}")

    # ----------------------------------------------------------------------
    # Load all tables needed by the robot
    # ----------------------------------------------------------------------
    def fetch_location_data(self):
        self.logger.info(f"[DBLoader] Opening SQLite DB: {self.db_path}")

        # SQL queries for all required tables
        queries = {
            "left_easy_dock": "SELECT * FROM left_easy_dock;",
            "right_easy_dock": "SELECT * FROM right_easy_dock;",
            "dock_location": "SELECT * FROM dock_location;",
            "dock_station_end_line": "SELECT * FROM dock_station_end_line;",
        }

        dataframes = {}
        conn = None

        try:
            conn = sqlite3.connect(self.db_path)

            for table_name, query in queries.items():
                try:
                    df = pd.read_sql(query, conn)
                    dataframes[table_name] = df
                    self.logger.info(
                        f"[DBLoader] Loaded table '{table_name}' ({len(df)} rows)"
                    )
                except Exception as e:
                    self.logger.error(
                        f"[DBLoader] ERROR: Cannot load table '{table_name}' → {e}"
                    )
                    dataframes[table_name] = pd.DataFrame()

        except Exception as e:
            self.logger.error(
                f"[DBLoader] ERROR: Cannot open database → {e}\n"
                f"{traceback.format_exc()}"
            )
            raise

        finally:
            if conn:
                try:
                    conn.close()
                except Exception:
                    pass

        # Convert raw dataframes into dictionaries
        left_easy = self._make_dict(
            dataframes["left_easy_dock"],
            "easy_dock_name",
            ["x", "y", "z", "W"],
            "left_easy_dock",
        )

        right_easy = self._make_dict(
            dataframes["right_easy_dock"],
            "easy_dock_name",
            ["x", "y", "z", "W"],
            "right_easy_dock",
        )

        dock_locations = self._make_dict(
            dataframes["dock_location"],
            "dock_name",
            ["x_m", "y_m", "pose_z", "pose_w"],
            "dock_location",
        )

        dock_station_end = self._make_dict(
            dataframes["dock_station_end_line"],
            "station_name",
            ["station_x", "station_y", "pose_z", "pose_w"],
            "dock_station_end_line",
        )

        # Build station → level mapping
        station_level = self._extract_station_levels(dataframes["dock_station_end_line"])

        self.logger.info("[DBLoader] All dictionaries constructed successfully.")

        return (
            left_easy,
            right_easy,
            dock_locations,
            dock_station_end,
            station_level,
        )

    # ----------------------------------------------------------------------
    # Converts dataframe into dictionary
    # ----------------------------------------------------------------------
    def _make_dict(self, df, key_col, value_cols, table_name):
        if df.empty:
            self.logger.warn(f"[DBLoader] Table '{table_name}' is empty or missing.")
            return {}

        # Check required columns
        for col in [key_col] + value_cols:
            if col not in df.columns:
                self.logger.error(
                    f"[DBLoader] ERROR: Table '{table_name}' missing column '{col}'"
                )
                return {}

        try:
            df = df.set_index(key_col)[value_cols].astype(float)
            output = df.apply(lambda row: row.tolist(), axis=1).to_dict()
        except Exception as e:
            self.logger.error(
                f"[DBLoader] ERROR parsing table '{table_name}': {e}\n"
                f"{traceback.format_exc()}"
            )
            return {}

        return output

    # ----------------------------------------------------------------------
    # Extract station level dictionary
    # ----------------------------------------------------------------------
    def _extract_station_levels(self, df):
        if df.empty:
            self.logger.warn(
                "[DBLoader] dock_station_end_line table empty — station_level_dict = {}"
            )
            return {}

        if "station_name" not in df.columns or "level" not in df.columns:
            self.logger.warn(
                "[DBLoader] Missing station_name or level column → station_level_dict empty."
            )
            return {}

        try:
            station_levels = dict(
                zip(df["station_name"], df["level"].astype(int))
            )
        except Exception as e:
            self.logger.error(
                f"[DBLoader] Error converting station levels: {e}\n"
                f"{traceback.format_exc()}"
            )
            station_levels = {}

        return station_levels
