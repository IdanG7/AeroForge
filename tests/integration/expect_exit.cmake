# Runs a command and checks how it ended, for the tests that need an exact exit code (ctest can
# only say "zero or not zero", or match the output).
#
#   cmake -DCOMMAND=<program|arg|arg...> -DEXPECT_EXIT=<n>
#         [-DEXPECT_OUTPUT=<regex>] [-DFORBID_OUTPUT=<regex>] [-DEXPECT_ABSENT=<path>]
#         [-DWORKING_DIRECTORY=<dir>] -P expect_exit.cmake
#
# COMMAND's pieces are separated by "|" (a ";" would be split by the caller). The output checked
# is standard output and standard error together. EXPECT_ABSENT: nothing may exist at that path
# afterwards (a refused run must not write its file).

if(NOT DEFINED COMMAND OR NOT DEFINED EXPECT_EXIT)
  message(FATAL_ERROR "expect_exit.cmake needs -DCOMMAND and -DEXPECT_EXIT")
endif()

string(REPLACE "|" ";" _command "${COMMAND}")
if(DEFINED WORKING_DIRECTORY)
  set(_workdir WORKING_DIRECTORY "${WORKING_DIRECTORY}")
endif()

execute_process(
  COMMAND ${_command}
  ${_workdir}
  RESULT_VARIABLE _code
  OUTPUT_VARIABLE _out
  ERROR_VARIABLE _err
  TIMEOUT 300)
set(_all "${_out}${_err}")

set(_problems "")
if(NOT "${_code}" STREQUAL "${EXPECT_EXIT}")
  string(APPEND _problems "exit code ${_code}, expected ${EXPECT_EXIT}\n")
endif()
if(DEFINED EXPECT_OUTPUT AND NOT "${_all}" MATCHES "${EXPECT_OUTPUT}")
  string(APPEND _problems "the output does not match '${EXPECT_OUTPUT}'\n")
endif()
if(DEFINED FORBID_OUTPUT AND "${_all}" MATCHES "${FORBID_OUTPUT}")
  string(APPEND _problems "the output matches '${FORBID_OUTPUT}', which it must not\n")
endif()
if(DEFINED EXPECT_ABSENT AND EXISTS "${EXPECT_ABSENT}")
  string(APPEND _problems "${EXPECT_ABSENT} exists, and must not\n")
endif()

if(_problems)
  message("${_all}")
  message(FATAL_ERROR "${_problems}")
endif()
