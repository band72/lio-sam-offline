# MCAP 2.2.0 trusts the file it reads. Run in its source folder once it is unpacked. Each change stops the build if the text
# it replaces is not there.
function(patch file old new)
  file(READ "${file}" text)
  string(FIND "${text}" "${new}" done)
  if(NOT done EQUAL -1)
    return()
  endif()
  string(FIND "${text}" "${old}" at)
  if(at EQUAL -1)
    message(FATAL_ERROR "patch-mcap: ${file} is not as expected")
  endif()
  string(REPLACE "${old}" "${new}" text "${text}")
  file(WRITE "${file}" "${text}")
endfunction()

# A message index that points past its chunk: there is no record to look at.
patch(cpp/mcap/include/mcap/reader.inl
  "      status_ = recordReader_.status();\n      if (!status_.ok()) {\n        return false;\n      }\n      if (record->opcode != OpCode::Message) {"
  "      status_ = recordReader_.status();\n      if (status_.ok() && !record) {\n        status_ = Status(StatusCode::InvalidRecord, \"a message index points past its chunk\");\n      }\n      if (!status_.ok()) {\n        return false;\n      }\n      if (record->opcode != OpCode::Message) {")
# Writing nothing passes a null pointer to fwrite, which the address checks rightly refuse.
patch(cpp/mcap/include/mcap/writer.inl
  "const size_t written = std::fwrite(data, 1, size, file_);"
  "const size_t written = size == 0 ? 0 : std::fwrite(data, 1, size, file_);")
