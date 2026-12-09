"""Business records inherit the PLC serial from their own vehicle_run."""

RUN_TABLES = (
    "radar_measure", "hik_photo", "pallet_task", "verticality_check",
    "transfer_log", "mech_db200_compare", "radar_db200_link",
)

# Lock the owning run during a business write. A concurrent serial assignment
# will either see this row during backfill, or finish before this read.
SERIAL_FOR_RUN = "(SELECT vehicle_serial FROM vehicle_run WHERE run_id=%s FOR SHARE)"


def fill_vehicle_serial(cursor, run_id, serial):
    for table in RUN_TABLES:
        cursor.execute(f"UPDATE `{table}` SET vehicle_serial=%s "
                       "WHERE run_id=%s AND vehicle_serial IS NULL", (serial, run_id))
