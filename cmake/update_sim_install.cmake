# 由 cmake --install 调用：记录 SDK 自己安装的仿真资源，在同前缀切换版本时清理旧资源。 清单中的路径相对于安装前缀，以支持
# --prefix 和 DESTDIR。保留用户另加的模型和库。
cmake_policy(VERSION 3.21)

# 预检已经核对整批库。新库由 CMake 记录实际安装路径，自有库升级用原子替换保留链接语义。
if(_sim_missing_libs)
  file(
    INSTALL
    DESTINATION "${CMAKE_INSTALL_PREFIX}/${_sdk_libdir}"
    TYPE FILE FILES ${_sim_missing_libs})
endif()
foreach(source IN LISTS _sim_updated_libs)
  cmake_path(GET source FILENAME name)
  replace_owned_runtime("${source}" "${_prefix}/${_sdk_libdir}" "${name}")
  list(APPEND CMAKE_INSTALL_MANIFEST_FILES
       "${CMAKE_INSTALL_PREFIX}/${_sdk_libdir}/${name}")
endforeach()

set(_new_files "${CMAKE_INSTALL_MANIFEST_FILES}")
list(REMOVE_ITEM _new_files ${_before_sim})
set(_current "${_preexisting_libs}")
foreach(_file IN LISTS _new_files)
  file(RELATIVE_PATH _rel "${CMAKE_INSTALL_PREFIX}" "${_file}")
  list(APPEND _current "${_rel}")
endforeach()

# 只清理仿真清单中归属 SDK 的运行库。无归属记录的旧安装可能与用户共用库目录。
set(_runtime_pattern
    "^lib((mujoco|glfw)[.]so([.][0-9]+)*|mujoco([.][0-9]+)*[.]dylib)$")
if(NOT EXISTS "${_manifest}" AND EXISTS "${_previous_manifest}")
  # 兼容旧构建目录：只接受同一安装前缀、并且在上一次 CMake 安装清单里出现的资源。
  file(STRINGS "${_previous_manifest}" _previous_files)
  foreach(_file IN LISTS _previous_files)
    file(RELATIVE_PATH _rel "${CMAKE_INSTALL_PREFIX}" "${_file}")
    # 旧清单不区分系统中已有的库，只有模型和私有 viewer 可以确认为 SDK 资源。
    get_filename_component(_previous_name "${_rel}" NAME)
    if(NOT _previous_name MATCHES "${_runtime_pattern}")
      list(APPEND _old "${_rel}")
    endif()
  endforeach()
endif()
foreach(_rel IN LISTS _old)
  if(_rel IN_LIST _current
     OR IS_ABSOLUTE "${_rel}"
     OR _rel MATCHES "(^|/)[.][.](/|$)")
    continue()
  endif()
  get_filename_component(_dir "${_rel}" DIRECTORY)
  get_filename_component(_name "${_rel}" NAME)
  cmake_path(SET _runtime_rel NORMALIZE "${_sdk_libdir}/${_name}")
  if(_rel MATCHES "^share/sim/models/(desktop_g|arm|gripper|assemblies|scenes)/"
     OR _rel STREQUAL "share/sim/models/README.md"
     OR _rel STREQUAL _viewer_rel
     OR (_rel STREQUAL _runtime_rel AND _name MATCHES "${_runtime_pattern}"))
    check_install_directory("${_prefix}" "${_prefix}/${_dir}")
    file(REMOVE "${_prefix}/${_rel}")
    # 清理旧模型布局遗留的空目录；rmdir 遇到用户文件或当前模型就停止。
    while(_dir MATCHES "^share/sim/models/")
      execute_process(
        COMMAND rmdir "${_prefix}/${_dir}"
        RESULT_VARIABLE _not_empty
        ERROR_QUIET)
      if(NOT _not_empty EQUAL 0)
        break()
      endif()
      get_filename_component(_dir "${_dir}" DIRECTORY)
    endwhile()
  endif()
endforeach()
file(MAKE_DIRECTORY "${_prefix}/share")
set(_entries "")
foreach(_rel IN LISTS _current)
  if(_rel IN_LIST _preexisting_libs AND NOT _rel IN_LIST _old)
    # = 表示安装前已存在的共享库：可随包发布，但切换配置不能删除宿主机的库。
    list(APPEND _entries "=${_rel}")
  else()
    list(APPEND _entries "${_rel}")
  endif()
endforeach()
list(JOIN _entries "\n" _content)
# 临时清单若是上次遗留的链接，先解除链接再写入。
file(REMOVE "${_manifest}.tmp")
file(WRITE "${_manifest}.tmp" "${_content}")
file(RENAME "${_manifest}.tmp" "${_manifest}")
