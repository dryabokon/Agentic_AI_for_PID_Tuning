#!/bin/bash
#----------------------------------------------------------------------------------------------------------------------
docker_xitl_name="sitlserver"
docker_xitl_file="Dockerfile_SITL_PX4_and_ardu"
#----------------------------------------------------------------------------------------------------------------------
docker build --network=host -f "$docker_xitl_file" -t "$docker_xitl_name" .
