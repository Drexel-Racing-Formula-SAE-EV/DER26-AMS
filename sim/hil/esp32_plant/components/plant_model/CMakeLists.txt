# Author: Mahad Faisal* (2026)
idf_component_register(
    SRCS
        "plant_model_adapter.c"
        "drev_75s6p_p42a_accumulator_plant_v3_ams_outputs_validated.c"
        "look2_iflf_binlc.c"
        "look2_iflf_pbinlc.c"
        "const_params.c"
    INCLUDE_DIRS "."
)
