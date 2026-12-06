# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

if(EXISTS "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitclone-lastrun.txt" AND EXISTS "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitinfo.txt" AND
  "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitclone-lastrun.txt" IS_NEWER_THAN "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitinfo.txt")
  message(VERBOSE
    "Avoiding repeated git clone, stamp file is up to date: "
    "'/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitclone-lastrun.txt'"
  )
  return()
endif()

# Even at VERBOSE level, we don't want to see the commands executed, but
# enabling them to be shown for DEBUG may be useful to help diagnose problems.
cmake_language(GET_MESSAGE_LOG_LEVEL active_log_level)
if(active_log_level MATCHES "DEBUG|TRACE")
  set(maybe_show_command COMMAND_ECHO STDOUT)
else()
  set(maybe_show_command "")
endif()

execute_process(
  COMMAND ${CMAKE_COMMAND} -E rm -rf "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-src"
  RESULT_VARIABLE error_code
  ${maybe_show_command}
)
if(error_code)
  message(FATAL_ERROR "Failed to remove directory: '/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-src'")
endif()

# try the clone 3 times in case there is an odd git clone issue
set(error_code 1)
set(number_of_tries 0)
while(error_code AND number_of_tries LESS 3)
  execute_process(
    COMMAND "/usr/bin/git"
            clone --no-checkout --config "advice.detachedHead=false" "https://github.com/FreeRTOS/FreeRTOS-Kernel.git" "freertos_kernel-src"
    WORKING_DIRECTORY "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps"
    RESULT_VARIABLE error_code
    ${maybe_show_command}
  )
  math(EXPR number_of_tries "${number_of_tries} + 1")
endwhile()
if(number_of_tries GREATER 1)
  message(NOTICE "Had to git clone more than once: ${number_of_tries} times.")
endif()
if(error_code)
  message(FATAL_ERROR "Failed to clone repository: 'https://github.com/FreeRTOS/FreeRTOS-Kernel.git'")
endif()

execute_process(
  COMMAND "/usr/bin/git"
          checkout "V11.1.0" --
  WORKING_DIRECTORY "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-src"
  RESULT_VARIABLE error_code
  ${maybe_show_command}
)
if(error_code)
  message(FATAL_ERROR "Failed to checkout tag: 'V11.1.0'")
endif()

set(init_submodules TRUE)
if(init_submodules)
  execute_process(
    COMMAND "/usr/bin/git" 
            submodule update --recursive --init 
    WORKING_DIRECTORY "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-src"
    RESULT_VARIABLE error_code
    ${maybe_show_command}
  )
endif()
if(error_code)
  message(FATAL_ERROR "Failed to update submodules in: '/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-src'")
endif()

# Complete success, update the script-last-run stamp file:
#
execute_process(
  COMMAND ${CMAKE_COMMAND} -E copy "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitinfo.txt" "/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitclone-lastrun.txt"
  RESULT_VARIABLE error_code
  ${maybe_show_command}
)
if(error_code)
  message(FATAL_ERROR "Failed to copy script-last-run stamp file: '/mnt/c/Users/lover/ISS/MIDAS-Software/MIDAS/src/new-silsim/build/_deps/freertos_kernel-subbuild/freertos_kernel-populate-prefix/src/freertos_kernel-populate-stamp/freertos_kernel-populate-gitclone-lastrun.txt'")
endif()
