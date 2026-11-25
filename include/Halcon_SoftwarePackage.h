#include "Halcon.h"
#if defined(_WIN32) || defined(_WIN64)
#define EXPORTS_API __declspec(dllexport)
#else
#define EXPORTS_API __attribute__((visibility("default")))
#endif
#define 正确 2
#ifdef __cplusplus
extern "C" {
#endif
#pragma region sqlite
	extern EXPORTS_API Herror Hsqlite3_open(Hproc_handle proc_handle);
	extern EXPORTS_API Herror Hsqlite3_close(Hproc_handle proc_handle);
	extern EXPORTS_API Herror Hsqlite3_exec(Hproc_handle proc_handle);
	extern EXPORTS_API Herror Hsqlite3_exec_callback(Hproc_handle proc_handle);
	extern EXPORTS_API Herror Hsqlite3_loadOrSaveDb(Hproc_handle proc_handle);
#pragma endregion
#pragma region modbus

extern EXPORTS_API Herror Hmodbus_rtu_connect(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_tcp_connect(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_close(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_set_slave_ID(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_write_bit(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_write_bits(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_write_register(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_write_registers(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_read_registers(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_read_bits(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_write_register_float(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_read_register_float(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_write_register_int(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_read_register_int(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmodbus_read_inputbits(Hproc_handle proc_handle);	
extern EXPORTS_API Herror Hmodbus_strerror(Hproc_handle proc_handle);

#pragma endregion

#pragma region spdlog
extern EXPORTS_API Herror Hspdlog_init_thread_pool(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_basic_logger_mt(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_rotating_logger_mt(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_daily_logger_mt(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_stdout_color_mt(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_get(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_log(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_trace(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_debug(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_info(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_warn(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_err(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_critical(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_set_level(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_set_pattern(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_flush(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_flush_on(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_drop(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_drop_all(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hspdlog_shutdown(Hproc_handle proc_handle);
#pragma endregion

#pragma region mysql
extern EXPORTS_API Herror Hmysql_real_connect(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmysql_query(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hmysql_store_result(Hproc_handle proc_handle);
#pragma endregion

#pragma region opencv_exiv2
extern EXPORTS_API Herror HCremap(Hproc_handle proc_handle);
extern EXPORTS_API Herror HPNGOut(Hproc_handle proc_handle);
extern EXPORTS_API Herror HPNGIn(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCadd_roi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCmul_roi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCsub_B_roi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCdiv_B_roi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCdiv_A_roi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCsub_A_roi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCCLAHE_image(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCWriteImageExif(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_orb_detect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_akaze_detect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_sift_detect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_bf_knn_match(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_estimate_affine_partial2d(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_estimate_rigid_2d(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_affine_trans_image(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_write_image(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_mat_mul(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_median_blur(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_resize(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_reshape(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_filter2d(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gaussian_kernel(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_sep_filter2d(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_measure_pos(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_circle_measure_pos(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_circle_fit(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_plane_fit(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_plane_fit_multi(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_blur(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_subtract(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_add(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_add_masked(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_subtract_masked(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_multiply(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_multiply_masked(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_divide(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_divide_masked(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_add_weighted(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_solve(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_estimate_affine_2d(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_threshold_triangle(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_threshold(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_in_range(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_morphology_ex(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_erosion_rect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_dilation_rect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_opening_rect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_closing_rect(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_erosion_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_dilation_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_opening_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_gray_closing_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_calc_hist(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_match_template(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_kmeans(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_multi_frame_median(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_sobel(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCcv_magnitude(Hproc_handle proc_handle);
#pragma endregion

#pragma region cv_region
extern EXPORTS_API Herror Hcv_union2(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_intersection(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_connection(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_connection_ex(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_select_shape(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_region_features(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_gray_features(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_union1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_difference(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_complement(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_symm_difference(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_fill_up(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_gen_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_gen_rectangle1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_gen_rectangle2(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_area_center(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_smallest_rectangle1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_smallest_rectangle2(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_smallest_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_elliptic_axis(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_contlength(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_circularity(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_compactness(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_convexity(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_rectangularity(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_anisometry(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_bulkiness(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_structure_factor(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_shape_trans(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_shape_trans_ex(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_region_to_bin(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_bin_to_region(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_erosion_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_dilation_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_erosion_rectangle1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_opening_rectangle1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_closing_rectangle1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_opening_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_closing_circle(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_dilation_rectangle1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_geom_create(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_geom_fit(Hproc_handle proc_handle);
#pragma endregion

#pragma region math
extern EXPORTS_API Herror HCstd_nth_element(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCstd_sort(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCstd_lower_bound(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCeigen_svd(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCeigen_ldlt(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCeigen_llt(Hproc_handle proc_handle);
extern EXPORTS_API Herror HCarma_interp1(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_lm_create(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_lm_fit(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_linear_create(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_linear_fit(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hcv_fit_clear(Hproc_handle proc_handle);

/* ---- Dict 模块：hdict_core（字典句柄） + hparams_core（json 参数树） ---- */
extern EXPORTS_API Herror Hhdict_create(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_copy(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_set_tuple(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_get_tuple(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_set_subdict(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_get_keys(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_key_exists(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_key_kind(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_remove_key(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_set_object(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hhdict_get_object(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hparam_create(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hload_param(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hparam_to_json(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hjson_to_param(Hproc_handle proc_handle);

/* ---- OpenVINO / YOLO26-seg 模块（原 Halcon_YouloBe 包并入；算法在 yolo_core/） ---- */
extern EXPORTS_API Herror Hopenvino_load_model(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hyolo_seg_detect(Hproc_handle proc_handle);
/* ---- OpenVINO / ResUNet34 语义分割模块（算法在 seg_core/） ---- */
extern EXPORTS_API Herror Hsemseg_load_model(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hsemseg_predict(Hproc_handle proc_handle);
/* ---- TensorRT / ResUNet34 语义分割模块（ONNX → engine 编译缓存，算法在 seg_core/） ---- */
extern EXPORTS_API Herror Hsemseg_trt_load_model(Hproc_handle proc_handle);
extern EXPORTS_API Herror Hsemseg_trt_predict(Hproc_handle proc_handle);
#pragma endregion

/* ---- ParmUI 模块：parm_ui（参数配置窗口，Dear ImGui + GLFW） ---- */
extern EXPORTS_API Herror Hparm_ui_show(Hproc_handle proc_handle);


#ifdef __cplusplus
}
#endif 


