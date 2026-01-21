# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/emrecan/Desktop/esp/esp-idf/components/bootloader/subproject"
  "/home/emrecan/Desktop/grad/build/bootloader"
  "/home/emrecan/Desktop/grad/build/bootloader-prefix"
  "/home/emrecan/Desktop/grad/build/bootloader-prefix/tmp"
  "/home/emrecan/Desktop/grad/build/bootloader-prefix/src/bootloader-stamp"
  "/home/emrecan/Desktop/grad/build/bootloader-prefix/src"
  "/home/emrecan/Desktop/grad/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/emrecan/Desktop/grad/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/emrecan/Desktop/grad/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
