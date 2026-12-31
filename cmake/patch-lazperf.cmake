# laz-perf 3.4.0 trusts the file it reads: a damaged LAZ file ends the program instead of raising an error.
# Run in its source folder once it is unpacked. Each change stops the build if the text it replaces is not there.
function(patch file old new)
  file(READ "${file}" text)
  string(FIND "${text}" "${new}" done)
  if(NOT done EQUAL -1)
    return()
  endif()
  string(FIND "${text}" "${old}" at)
  if(at EQUAL -1)
    message(FATAL_ERROR "patch-lazperf: ${file} is not as expected")
  endif()
  string(REPLACE "${old}" "${new}" text "${text}")
  file(WRITE "${file}" "${text}")
endfunction()

# Compressed points of LAS 1.4: never read past the end of what was taken from the file.
patch(cpp/lazperf/streams.hpp "return buf[idx++];" "return buf.at(idx++);")
# A point format it cannot read, or fewer chunks listed than the points need.
patch(cpp/lazperf/readers.cpp
  "            // reset chunk state\n"
  "            if (!pdecompressor)\n                throw error(\"Unsupported point format.\");\n            if (current_chunk && current_chunk + 1 >= chunks.data() + chunks.size())\n                throw error(\"The chunk table is wrong.\");\n            if (chunks.empty())\n                throw error(\"The chunk table is wrong.\");\n\n            // reset chunk state\n")
# More chunks than points.
patch(cpp/lazperf/readers.cpp
  "    // Allocate enough room for the chunk table"
  "    if (chunk_table_header.chunk_count > pointCount())\n        throw error(\"Bad chunk table. Too many chunks.\");\n\n    // Allocate enough room for the chunk table")
# A damaged size would reserve gigabytes before the file proves too short.
patch(cpp/lazperf/streams.hpp
  "        buf.resize(bytes);"
  "        if (bytes > (1u << 28))\n            throw std::length_error(\"A compressed block is impossibly large.\");\n        buf.resize(bytes);")
