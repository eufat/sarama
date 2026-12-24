# PlatformIO drives compilation with SCons and skips IDF's custom Ninja
# commands. Run the same Espressif packer and aligned assembler generator.
set(dl "${components}/espressif__esp-dl/fbs_loader")
set(model "${components}/espressif__pedestrian_detect/models/s3/pedestrian_detect_pico_s8_v1.espdl")
set(packed "${output}/espdl_models/pedestrian_detect.espdl")
file(MAKE_DIRECTORY "${output}/espdl_models")
execute_process(COMMAND "${python}" "${dl}/pack_espdl_models.py"
                --model_path "${model}" --out_file "${packed}"
                COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND "${CMAKE_COMMAND}" "-DDATA_FILE=${packed}"
                "-DSOURCE_FILE=${output}/pedestrian_detect.espdl.S"
                -DFILE_TYPE=BINARY -P "${dl}/cmake/data_file_embed_asm_aligned.cmake"
                COMMAND_ERROR_IS_FATAL ANY)
