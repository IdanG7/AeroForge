# Download and verify the model files described by models/*.json.
#
#   cmake -P tools/fetch_models.cmake
#   cmake -DMODEL=vittrack -P tools/fetch_models.cmake     # one manifest only
#   cmake -DCHECK_ONLY=ON -P tools/fetch_models.cmake      # verify, never download
#
# Never overwrites or deletes an existing model file. No network access is made
# when every file is already present with the right SHA-256.

cmake_minimum_required(VERSION 3.21)

get_filename_component(_repo "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(_models_dir "${_repo}/models")

# Read one string field from a manifest; stops with an error naming file and field.
function(_manifest_field out json manifest field)
  string(JSON _type ERROR_VARIABLE _err TYPE "${json}" "${field}")
  if(_err OR NOT _type STREQUAL "STRING" AND NOT (_type STREQUAL "NUMBER" AND field STREQUAL "size"))
    message(FATAL_ERROR "Malformed manifest ${manifest}: field '${field}' is missing or has the wrong type")
  endif()
  string(JSON _val ERROR_VARIABLE _err GET "${json}" "${field}")
  if(_err)
    message(FATAL_ERROR "Malformed manifest ${manifest}: field '${field}': ${_err}")
  endif()
  if(_val STREQUAL "")
    message(FATAL_ERROR "Malformed manifest ${manifest}: field '${field}' is empty")
  endif()
  set(${out} "${_val}" PARENT_SCOPE)
endfunction()

file(GLOB _manifests "${_models_dir}/*.json")
list(SORT _manifests)

set(_n_ok 0)
set(_n_fetched 0)
set(_n_seen 0)

foreach(_manifest IN LISTS _manifests)
  get_filename_component(_id "${_manifest}" NAME_WLE)
  if(MODEL AND NOT _id STREQUAL MODEL)
    continue()
  endif()
  math(EXPR _n_seen "${_n_seen} + 1")

  file(READ "${_manifest}" _json)
  set(_mname "models/${_id}.json")

  _manifest_field(_file "${_json}" "${_mname}" file)
  _manifest_field(_url "${_json}" "${_mname}" url)
  _manifest_field(_sha "${_json}" "${_mname}" sha256)
  _manifest_field(_size "${_json}" "${_mname}" size)
  _manifest_field(_licence "${_json}" "${_mname}" licence)
  _manifest_field(_source "${_json}" "${_mname}" source)

  # Rejects '/', '\', '..' and anything else outside a plain file-name character set.
  if(NOT _file MATCHES "^[A-Za-z0-9._-]+$" OR _file MATCHES "\\.\\.")
    message(FATAL_ERROR "Malformed manifest ${_mname}: field 'file' must be a bare file name, got '${_file}'")
  endif()
  if(NOT _url MATCHES "^https://[^ ]+$")
    message(FATAL_ERROR "Malformed manifest ${_mname}: field 'url' must start with https://, got '${_url}'")
  endif()
  string(LENGTH "${_sha}" _sha_len)  # CMake regex has no {n} quantifier
  if(NOT _sha_len EQUAL 64 OR NOT _sha MATCHES "^[0-9a-fA-F]+$")
    message(FATAL_ERROR "Malformed manifest ${_mname}: field 'sha256' must be 64 hex characters, got '${_sha}'")
  endif()
  if(NOT _size MATCHES "^[0-9]+$")
    message(FATAL_ERROR "Malformed manifest ${_mname}: field 'size' must be an integer number of bytes, got '${_size}'")
  endif()
  string(TOLOWER "${_sha}" _sha)

  set(_dest "${_models_dir}/${_file}")
  set(_part "${_dest}.part")

  if(EXISTS "${_dest}")
    file(SHA256 "${_dest}" _have)
    string(TOLOWER "${_have}" _have)
    if(_have STREQUAL _sha)
      message(STATUS "ok ${_file}")
      math(EXPR _n_ok "${_n_ok} + 1")
      continue()
    endif()
    message(FATAL_ERROR
      "${_file} exists but its SHA-256 does not match ${_mname}.\n"
      "  expected: ${_sha}\n"
      "  actual:   ${_have}\n"
      "The file was left untouched. Move or delete it yourself if you want a fresh download.")
  endif()

  if(CHECK_ONLY)
    message(FATAL_ERROR "${_file} is missing (CHECK_ONLY is on, so it is not downloaded). Run without -DCHECK_ONLY=ON to fetch it.")
  endif()

  message(STATUS "downloading ${_file} (${_size} bytes, ${_licence}) from ${_url}")
  file(REMOVE "${_part}")
  file(DOWNLOAD "${_url}" "${_part}"
       EXPECTED_HASH SHA256=${_sha}
       STATUS _status
       TLS_VERIFY ON)
  list(GET _status 0 _code)
  list(GET _status 1 _msg)
  if(NOT _code EQUAL 0)
    file(REMOVE "${_part}")
    message(FATAL_ERROR "Download of ${_file} failed: status ${_code} (${_msg}), url ${_url}")
  endif()

  file(SIZE "${_part}" _got_size)
  if(NOT _got_size EQUAL _size)
    file(REMOVE "${_part}")
    message(FATAL_ERROR "Download of ${_file} has ${_got_size} bytes, ${_mname} says ${_size}")
  endif()

  file(RENAME "${_part}" "${_dest}")
  message(STATUS "fetched ${_file}")
  math(EXPR _n_fetched "${_n_fetched} + 1")
endforeach()

if(MODEL AND _n_seen EQUAL 0)
  message(FATAL_ERROR "No manifest models/${MODEL}.json")
endif()

message(STATUS "models: ${_n_seen} checked, ${_n_ok} already ok, ${_n_fetched} downloaded")
