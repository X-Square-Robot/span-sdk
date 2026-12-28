# 安装时检查待写入的目录；允许指向同一前缀内的目录链接。
function(check_install_directory root directory)
    file(REAL_PATH "${root}" root_real)
    # 不存在的目录可能位于链接下；先找到最近的现有祖先再解析链接。
    set(parent "${directory}")
    while(NOT EXISTS "${parent}" AND NOT IS_SYMLINK "${parent}" AND NOT parent STREQUAL root)
        cmake_path(GET parent PARENT_PATH parent)
    endwhile()
    if((EXISTS "${parent}" OR IS_SYMLINK "${parent}") AND NOT IS_DIRECTORY "${parent}")
        message(FATAL_ERROR "Not an install directory: ${parent}")
    endif()
    file(REAL_PATH "${parent}" parent_real)
    cmake_path(IS_PREFIX root_real "${parent_real}" NORMALIZE inside)
    if(NOT inside)
        message(FATAL_ERROR "Install directory outside prefix: ${directory}")
    endif()
endfunction()

# 模型文件、窗口程序与清单都按普通文件安装。拒绝叶子链接，避免跟随其目标写入。
function(check_install_file root path)
    cmake_path(GET path PARENT_PATH directory)
    check_install_directory("${root}" "${directory}")
    if(IS_SYMLINK "${path}" OR IS_DIRECTORY "${path}")
        message(FATAL_ERROR "Expected regular install file: ${path}")
    endif()
endfunction()

# 从模型根目录收集交付文件并预检目标；返回相对路径供安装复用。
function(check_sim_model_files root source destination output)
    set(files README.md)
    foreach(component IN ITEMS arm gripper assemblies scenes)
        file(GLOB_RECURSE entries LIST_DIRECTORIES FALSE RELATIVE "${source}"
            "${source}/${component}/*.xml" "${source}/${component}/*.[sS][tT][lL]"
            "${source}/${component}/README.md")
        list(APPEND files ${entries})
    endforeach()
    foreach(entry IN LISTS files)
        check_install_file("${root}" "${destination}/${entry}")
    endforeach()
    set("${output}" "${files}" PARENT_SCOPE)
endfunction()

# 读取旧清单中的 SDK 自有条目；兼容旧版根目录布局的 ./ 前缀。
# output 指定调用者接收列表的变量名。无清单时返回空列表，读取失败则中止安装。
# 若同一路径同时被标为外部资源，保守地保留该资源。
function(read_owned_sim_files manifest output)
    set(owned "")
    if(EXISTS "${manifest}")
        file(STRINGS "${manifest}" entries)
        set(external "")
        foreach(entry IN LISTS entries)
            if(entry MATCHES "^=")
                string(REGEX REPLACE "^=([.]/)*" "" path "${entry}")
                list(APPEND external "${path}")
            else()
                string(REGEX REPLACE "^([.]/)+" "" path "${entry}")
                list(APPEND owned "${path}")
            endif()
        endforeach()
        list(REMOVE_ITEM owned ${external})
    endif()
    set("${output}" "${owned}" PARENT_SCOPE)
endfunction()
