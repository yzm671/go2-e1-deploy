# Keep the x86_64 runtime on the deployment host. The checkout supplies headers.
set(GO2_ORT_LIBRARY "$ENV{GO2_ORT_LIBRARY}" CACHE FILEPATH "ONNX Runtime 1.22.0 shared library")
if(NOT GO2_ORT_LIBRARY)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" -c
      "import pathlib, onnxruntime as ort; print(pathlib.Path(ort.__file__).parent / 'capi/libonnxruntime.so.1.22.0')"
    OUTPUT_VARIABLE GO2_ORT_LIBRARY OUTPUT_STRIP_TRAILING_WHITESPACE
  )
endif()
if(NOT EXISTS "${GO2_ORT_LIBRARY}" OR IS_DIRECTORY "${GO2_ORT_LIBRARY}")
  message(FATAL_ERROR "Set GO2_ORT_LIBRARY to libonnxruntime.so.1.22.0 or use the onnxruntime==1.22.0 CPU wheel.")
endif()
set(GO2_ORT_LINK "${CMAKE_BINARY_DIR}/libonnxruntime.so.1")
configure_file("${GO2_ORT_LIBRARY}" "${GO2_ORT_LINK}" COPYONLY)
list(APPEND CMAKE_BUILD_RPATH "${CMAKE_BINARY_DIR}")
