# 宣告新增的 C++ 模組原始檔案
SRC +=  src/ext-iwls/fanout_aware_optimizer.cpp \
        src/ext-iwls/ext_iwls_cmd.cpp \
        src/ext-iwls/post_map_buffer.cpp

# 將延伸標頭檔目錄納入編譯 Include 路徑
INCLUDES += -I$(basic_path)/src/ext-iwls
