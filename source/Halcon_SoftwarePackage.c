#include <stdio.h>
#include "Halcon_SoftwarePackage.h"
#pragma region StringByImage

Herror HSetStringByImageIn(Hproc_handle proc_handle)
{
	//Hcpar  StrKey;
	Hkey  out_obj_key, out_image_key;

	//HAllocStringMem(proc_handle, 32768);
	//HGetSPar(proc_handle, 1, STRING_PAR, &StrKey, 1);

	char const* const* strPtrArr;   // 指向 HALCON 内部指针数组
	INT4_8           strCount;      // 实际字符串个数
	// 获取整个 STRING 数组（不拷贝）
	HGetPElemS(proc_handle, 1, CONV_NONE, &strPtrArr, &strCount);
	if(strCount != 1 )
	{
		return H__LINE__; // 没有字符串，直接返回
	}

	Himage outimage;
	int Height = 1;
	int Width = 1024;
	//char* II = StrKey.par.s;
	int string_len = strlen(strPtrArr[0]);
	//32768
	if ((string_len + 4) > 1024)
	{
		//Height = HTuple(string_len / 1024).TupleCeil();
		Height = ceil((string_len + 4)/1024.0) ;
	}
	else
	{
		Width = (string_len + 4) + 1;
	}
	HCkP(HNewImage(proc_handle, &outimage, BYTE_IMAGE, Width, Height));
	memcpy(outimage.pixel.b, &string_len, 4);
	memcpy(outimage.pixel.b + 4,strPtrArr[0], string_len);
	/***********************************************/
	HCrObj(proc_handle, 1, &out_obj_key);
	HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);//图像输出
	HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);
	return H_MSG_TRUE;
}

Herror HGetStringByImageOut(Hproc_handle proc_handle)
{
	Hkey      in_smallobj_key;
	Himage    insmallimage;
	HAllocStringMem(proc_handle, 32768);
	HGetObj(proc_handle, 1, 1, &in_smallobj_key);
	HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
	int Len;
	memcpy(&Len, insmallimage.pixel.b, 4);
	char* msg;
	HAllocTmp(proc_handle, &msg, Len + 1);
	strcpy(msg, (char*)insmallimage.pixel.b + 4);
	HPutElem(proc_handle, 1, &msg, 1, STRING_PAR);
	HFreeTmp(proc_handle, msg, Len + 1);

	return H_MSG_TRUE;
}
#pragma endregion
#pragma region sqlite

Herror CHsqlite3_open(Hproc_handle proc_handle)
{

	return Hsqlite3_open( proc_handle);
}
Herror CHsqlite3_close(Hproc_handle proc_handle)
{
   
	return Hsqlite3_close( proc_handle);
}


Herror CHsqlite3_exec(Hproc_handle proc_handle)
{
   
	return Hsqlite3_exec( proc_handle);


}

Herror CHsqlite3_exec_callback(Hproc_handle proc_handle)
{

	return Hsqlite3_exec_callback( proc_handle);


}
Herror CHsqlite3_loadOrSaveDb(Hproc_handle proc_handle)
{

	return Hsqlite3_loadOrSaveDb( proc_handle);


}


#pragma endregion

#pragma region modbus
Herror CHmodbus_rtu_connect(Hproc_handle proc_handle)
{

	return Hmodbus_rtu_connect(proc_handle);
}
Herror CHmodbus_tcp_connect(Hproc_handle proc_handle)
{

	return Hmodbus_tcp_connect(proc_handle);
}
Herror CHmodbus_close(Hproc_handle proc_handle)
{
	return Hmodbus_close(proc_handle);
}
Herror CHmodbus_set_slave_ID(Hproc_handle proc_handle)
{
	return Hmodbus_set_slave_ID(proc_handle);
}

Herror CHmodbus_read_bits(Hproc_handle proc_handle)
{
	return Hmodbus_read_bits(proc_handle);
}

Herror CHmodbus_write_bit(Hproc_handle proc_handle)
{
	return Hmodbus_write_bit(proc_handle);
}

Herror CHmodbus_write_bits(Hproc_handle proc_handle)
{
	return Hmodbus_write_bits(proc_handle);
}

Herror CHmodbus_write_register(Hproc_handle proc_handle)
{
	return Hmodbus_write_register(proc_handle);
}

Herror CHmodbus_write_registers(Hproc_handle proc_handle)
{
	return Hmodbus_write_registers(proc_handle);
}

Herror CHmodbus_read_registers(Hproc_handle proc_handle)
{
	return Hmodbus_read_registers(proc_handle);
}

Herror CHmodbus_write_register_float(Hproc_handle proc_handle)
{
    return Hmodbus_write_register_float(proc_handle);
}

Herror CHmodbus_read_register_float(Hproc_handle proc_handle)
{
    return Hmodbus_read_register_float(proc_handle);
}

Herror CHmodbus_write_register_int(Hproc_handle proc_handle)
{
    return Hmodbus_write_register_int(proc_handle);
}

Herror CHmodbus_read_register_int(Hproc_handle proc_handle)
{
    return Hmodbus_read_register_int(proc_handle);
}
Herror CHmodbus_read_inputbits(Hproc_handle proc_handle)
{
	return Hmodbus_read_inputbits( proc_handle);
}
Herror CHmodbus_strerror(Hproc_handle proc_handle)
{
	return Hmodbus_strerror( proc_handle);
}

#pragma endregion

#pragma region spdlog
Herror CHspdlog_init_thread_pool(Hproc_handle proc_handle)
{
	return Hspdlog_init_thread_pool(proc_handle);
}
Herror CHspdlog_basic_logger_mt(Hproc_handle proc_handle)
{
	return Hspdlog_basic_logger_mt(proc_handle);
}
Herror CHspdlog_rotating_logger_mt(Hproc_handle proc_handle)
{
	return Hspdlog_rotating_logger_mt(proc_handle);
}
Herror CHspdlog_daily_logger_mt(Hproc_handle proc_handle)
{
	return Hspdlog_daily_logger_mt(proc_handle);
}
Herror CHspdlog_stdout_color_mt(Hproc_handle proc_handle)
{
	return Hspdlog_stdout_color_mt(proc_handle);
}
Herror CHspdlog_get(Hproc_handle proc_handle)
{
	return Hspdlog_get(proc_handle);
}
Herror CHspdlog_log(Hproc_handle proc_handle)
{
	return Hspdlog_log(proc_handle);
}
Herror CHspdlog_trace(Hproc_handle proc_handle)
{
	return Hspdlog_trace(proc_handle);
}
Herror CHspdlog_debug(Hproc_handle proc_handle)
{
	return Hspdlog_debug(proc_handle);
}
Herror CHspdlog_info(Hproc_handle proc_handle)
{
	return Hspdlog_info(proc_handle);
}
Herror CHspdlog_warn(Hproc_handle proc_handle)
{
	return Hspdlog_warn(proc_handle);
}
Herror CHspdlog_err(Hproc_handle proc_handle)
{
	return Hspdlog_err(proc_handle);
}
Herror CHspdlog_critical(Hproc_handle proc_handle)
{
	return Hspdlog_critical(proc_handle);
}
Herror CHspdlog_set_level(Hproc_handle proc_handle)
{
	return Hspdlog_set_level(proc_handle);
}
Herror CHspdlog_set_pattern(Hproc_handle proc_handle)
{
	return Hspdlog_set_pattern(proc_handle);
}
Herror CHspdlog_flush(Hproc_handle proc_handle)
{
	return Hspdlog_flush(proc_handle);
}
Herror CHspdlog_flush_on(Hproc_handle proc_handle)
{
	return Hspdlog_flush_on(proc_handle);
}
Herror CHspdlog_drop(Hproc_handle proc_handle)
{
	return Hspdlog_drop(proc_handle);
}
Herror CHspdlog_drop_all(Hproc_handle proc_handle)
{
	return Hspdlog_drop_all(proc_handle);
}
Herror CHspdlog_shutdown(Hproc_handle proc_handle)
{
	return Hspdlog_shutdown(proc_handle);
}
#pragma endregion

#pragma region mysql
Herror CHmysql_real_connect(Hproc_handle proc_handle)
{
	return Hmysql_real_connect(proc_handle);
}
Herror CHmysql_query(Hproc_handle proc_handle)
{
	return Hmysql_query(proc_handle);
}
Herror CHmysql_store_result(Hproc_handle proc_handle)
{
	return Hmysql_store_result(proc_handle);
}
#pragma endregion

#pragma region opencv_exiv2
Herror CHCremap(Hproc_handle proc_handle)
{
    return HCremap(proc_handle);
}

Herror CHPNGOut(Hproc_handle proc_handle)
{
    return HPNGOut(proc_handle);
}

Herror CHPNGIn(Hproc_handle proc_handle)
{
    return HPNGIn(proc_handle);
}

Herror Cadd_roi(Hproc_handle proc_handle)
{
    return HCadd_roi(proc_handle);
}

Herror Cmul_roi(Hproc_handle proc_handle)
{
    return HCmul_roi(proc_handle);
}

Herror Csub_B_roi(Hproc_handle proc_handle)
{
    return HCsub_B_roi(proc_handle);
}

Herror Cdiv_B_roi(Hproc_handle proc_handle)
{
    return HCdiv_B_roi(proc_handle);
}

Herror Cdiv_A_roi(Hproc_handle proc_handle)
{
    return HCdiv_A_roi(proc_handle);
}

Herror Csub_A_roi(Hproc_handle proc_handle)
{
    return HCsub_A_roi(proc_handle);
}

Herror CCLAHE_image(Hproc_handle proc_handle)
{
    return HCCLAHE_image(proc_handle);
}

Herror CWriteImageExif(Hproc_handle proc_handle)
{
    return HCWriteImageExif(proc_handle);
}

Herror Ccv_orb_detect(Hproc_handle proc_handle)
{
    return HCcv_orb_detect(proc_handle);
}

Herror Ccv_akaze_detect(Hproc_handle proc_handle)
{
    return HCcv_akaze_detect(proc_handle);
}

Herror Ccv_sift_detect(Hproc_handle proc_handle)
{
    return HCcv_sift_detect(proc_handle);
}

Herror Ccv_bf_knn_match(Hproc_handle proc_handle)
{
    return HCcv_bf_knn_match(proc_handle);
}

Herror Ccv_estimate_affine_partial2d(Hproc_handle proc_handle)
{
    return HCcv_estimate_affine_partial2d(proc_handle);
}

Herror Ccv_estimate_rigid_2d(Hproc_handle proc_handle)
{
    return HCcv_estimate_rigid_2d(proc_handle);
}

Herror Ccv_affine_trans_image(Hproc_handle proc_handle)
{
    return HCcv_affine_trans_image(proc_handle);
}

Herror Ccv_write_image(Hproc_handle proc_handle)
{
    return HCcv_write_image(proc_handle);
}

Herror Ccv_mat_mul(Hproc_handle proc_handle)
{
    return HCcv_mat_mul(proc_handle);
}
Herror Ccv_median_blur(Hproc_handle proc_handle)
{
    return HCcv_median_blur(proc_handle);
}

Herror Ccv_resize(Hproc_handle proc_handle)
{
    return HCcv_resize(proc_handle);
}

Herror Ccv_reshape(Hproc_handle proc_handle)
{
    return HCcv_reshape(proc_handle);
}

Herror Ccv_filter2d(Hproc_handle proc_handle)
{
    return HCcv_filter2d(proc_handle);
}

Herror Ccv_gaussian_kernel(Hproc_handle proc_handle)
{
    return HCcv_gaussian_kernel(proc_handle);
}

Herror Ccv_sep_filter2d(Hproc_handle proc_handle)
{
    return HCcv_sep_filter2d(proc_handle);
}

Herror Ccv_measure_pos(Hproc_handle proc_handle)
{
    return HCcv_measure_pos(proc_handle);
}

Herror Ccv_circle_measure_pos(Hproc_handle proc_handle)
{
    return HCcv_circle_measure_pos(proc_handle);
}

Herror Ccv_circle_fit(Hproc_handle proc_handle)
{
    return HCcv_circle_fit(proc_handle);
}

Herror Ccv_plane_fit(Hproc_handle proc_handle)
{
    return HCcv_plane_fit(proc_handle);
}

Herror Ccv_plane_fit_multi(Hproc_handle proc_handle)
{
    return HCcv_plane_fit_multi(proc_handle);
}

Herror Ccv_blur(Hproc_handle proc_handle)
{
    return HCcv_blur(proc_handle);
}

Herror Ccv_subtract(Hproc_handle proc_handle)
{
    return HCcv_subtract(proc_handle);
}

Herror Ccv_add(Hproc_handle proc_handle)
{
    return HCcv_add(proc_handle);
}

Herror Ccv_add_masked(Hproc_handle proc_handle)
{
    return HCcv_add_masked(proc_handle);
}

Herror Ccv_subtract_masked(Hproc_handle proc_handle)
{
    return HCcv_subtract_masked(proc_handle);
}

Herror Ccv_multiply(Hproc_handle proc_handle)
{
    return HCcv_multiply(proc_handle);
}

Herror Ccv_multiply_masked(Hproc_handle proc_handle)
{
    return HCcv_multiply_masked(proc_handle);
}

Herror Ccv_divide(Hproc_handle proc_handle)
{
    return HCcv_divide(proc_handle);
}

Herror Ccv_divide_masked(Hproc_handle proc_handle)
{
    return HCcv_divide_masked(proc_handle);
}

Herror Ccv_add_weighted(Hproc_handle proc_handle)
{
    return HCcv_add_weighted(proc_handle);
}

Herror Ccv_solve(Hproc_handle proc_handle)
{
    return HCcv_solve(proc_handle);
}

Herror Ccv_estimate_affine_2d(Hproc_handle proc_handle)
{
    return HCcv_estimate_affine_2d(proc_handle);
}

Herror Ccv_threshold_triangle(Hproc_handle proc_handle)
{
    return HCcv_threshold_triangle(proc_handle);
}

Herror Ccv_threshold(Hproc_handle proc_handle)
{
    return HCcv_threshold(proc_handle);
}

Herror Ccv_in_range(Hproc_handle proc_handle)
{
    return HCcv_in_range(proc_handle);
}

Herror Ccv_calc_hist(Hproc_handle proc_handle)
{
    return HCcv_calc_hist(proc_handle);
}

Herror Ccv_match_template(Hproc_handle proc_handle)
{
    return HCcv_match_template(proc_handle);
}

Herror Ccv_kmeans(Hproc_handle proc_handle)
{
    return HCcv_kmeans(proc_handle);
}

Herror Ccv_multi_frame_median(Hproc_handle proc_handle)
{
    return HCcv_multi_frame_median(proc_handle);
}

Herror Ccv_sobel(Hproc_handle proc_handle)
{
    return HCcv_sobel(proc_handle);
}

Herror Ccv_magnitude(Hproc_handle proc_handle)
{
    return HCcv_magnitude(proc_handle);
}
#pragma endregion

#pragma region math
Herror Cstd_nth_element(Hproc_handle proc_handle)
{
    return HCstd_nth_element(proc_handle);
}

Herror Cstd_sort(Hproc_handle proc_handle)
{
    return HCstd_sort(proc_handle);
}

Herror Cstd_lower_bound(Hproc_handle proc_handle)
{
    return HCstd_lower_bound(proc_handle);
}

Herror Ceigen_svd(Hproc_handle proc_handle)
{
    return HCeigen_svd(proc_handle);
}

Herror Ceigen_ldlt(Hproc_handle proc_handle)
{
    return HCeigen_ldlt(proc_handle);
}

Herror Ceigen_llt(Hproc_handle proc_handle)
{
    return HCeigen_llt(proc_handle);
}

Herror Carma_interp1(Hproc_handle proc_handle)
{
    return HCarma_interp1(proc_handle);
}




#pragma endregion

#pragma region cv_region
Herror CHcv_union2(Hproc_handle proc_handle)
{
    return Hcv_union2(proc_handle);
}

Herror CHcv_intersection(Hproc_handle proc_handle)
{
    return Hcv_intersection(proc_handle);
}

Herror CHcv_connection(Hproc_handle proc_handle)
{
    return Hcv_connection(proc_handle);
}

/* cv_connection_ex：同 cv_connection，另支持 CacheFeatures 预计算特征缓存 */
Herror CHcv_connection_ex(Hproc_handle proc_handle)
{
    return Hcv_connection_ex(proc_handle);
}

Herror CHcv_select_shape(Hproc_handle proc_handle)
{
    return Hcv_select_shape(proc_handle);
}

Herror CHcv_region_features(Hproc_handle proc_handle)
{
    return Hcv_region_features(proc_handle);
}

Herror CHcv_gray_features(Hproc_handle proc_handle)
{
    return Hcv_gray_features(proc_handle);
}

Herror CHcv_union1(Hproc_handle proc_handle)
{
    return Hcv_union1(proc_handle);
}

Herror CHcv_difference(Hproc_handle proc_handle)
{
    return Hcv_difference(proc_handle);
}

Herror CHcv_complement(Hproc_handle proc_handle)
{
    return Hcv_complement(proc_handle);
}

Herror CHcv_symm_difference(Hproc_handle proc_handle)
{
    return Hcv_symm_difference(proc_handle);
}

Herror CHcv_fill_up(Hproc_handle proc_handle)
{
    return Hcv_fill_up(proc_handle);
}

Herror CHcv_gen_circle(Hproc_handle proc_handle)
{
    return Hcv_gen_circle(proc_handle);
}

Herror CHcv_gen_rectangle1(Hproc_handle proc_handle)
{
    return Hcv_gen_rectangle1(proc_handle);
}

Herror CHcv_gen_rectangle2(Hproc_handle proc_handle)
{
    return Hcv_gen_rectangle2(proc_handle);
}

Herror CHcv_area_center(Hproc_handle proc_handle)
{
    return Hcv_area_center(proc_handle);
}

Herror CHcv_smallest_rectangle1(Hproc_handle proc_handle)
{
    return Hcv_smallest_rectangle1(proc_handle);
}

Herror CHcv_smallest_rectangle2(Hproc_handle proc_handle)
{
    return Hcv_smallest_rectangle2(proc_handle);
}

Herror CHcv_smallest_circle(Hproc_handle proc_handle)
{
    return Hcv_smallest_circle(proc_handle);
}

Herror CHcv_elliptic_axis(Hproc_handle proc_handle)
{
    return Hcv_elliptic_axis(proc_handle);
}

Herror CHcv_contlength(Hproc_handle proc_handle)
{
    return Hcv_contlength(proc_handle);
}

Herror CHcv_circularity(Hproc_handle proc_handle)
{
    return Hcv_circularity(proc_handle);
}

Herror CHcv_compactness(Hproc_handle proc_handle)
{
    return Hcv_compactness(proc_handle);
}

Herror CHcv_convexity(Hproc_handle proc_handle)
{
    return Hcv_convexity(proc_handle);
}

Herror CHcv_rectangularity(Hproc_handle proc_handle)
{
    return Hcv_rectangularity(proc_handle);
}

Herror CHcv_anisometry(Hproc_handle proc_handle)
{
    return Hcv_anisometry(proc_handle);
}

Herror CHcv_bulkiness(Hproc_handle proc_handle)
{
    return Hcv_bulkiness(proc_handle);
}

Herror CHcv_structure_factor(Hproc_handle proc_handle)
{
    return Hcv_structure_factor(proc_handle);
}

Herror CHcv_shape_trans(Hproc_handle proc_handle)
{
    return Hcv_shape_trans(proc_handle);
}

Herror CHcv_shape_trans_ex(Hproc_handle proc_handle)
{
    return Hcv_shape_trans_ex(proc_handle);
}

Herror CHcv_region_to_bin(Hproc_handle proc_handle)
{
    return Hcv_region_to_bin(proc_handle);
}

Herror CHcv_bin_to_region(Hproc_handle proc_handle)
{
    return Hcv_bin_to_region(proc_handle);
}

Herror CHcv_erosion_circle(Hproc_handle proc_handle)
{
    return Hcv_erosion_circle(proc_handle);
}

Herror CHcv_dilation_circle(Hproc_handle proc_handle)
{
    return Hcv_dilation_circle(proc_handle);
}

Herror CHcv_erosion_rectangle1(Hproc_handle proc_handle)
{
    return Hcv_erosion_rectangle1(proc_handle);
}

Herror CHcv_opening_rectangle1(Hproc_handle proc_handle)
{
    return Hcv_opening_rectangle1(proc_handle);
}

Herror CHcv_closing_rectangle1(Hproc_handle proc_handle)
{
    return Hcv_closing_rectangle1(proc_handle);
}

Herror CHcv_opening_circle(Hproc_handle proc_handle)
{
    return Hcv_opening_circle(proc_handle);
}

Herror CHcv_closing_circle(Hproc_handle proc_handle)
{
    return Hcv_closing_circle(proc_handle);
}
Herror CHcv_dilation_rectangle1(Hproc_handle proc_handle)
{
    return Hcv_dilation_rectangle1(proc_handle);
}

Herror Ccv_morphology_ex(Hproc_handle proc_handle)
{
    return HCcv_morphology_ex(proc_handle);
}

Herror Ccv_gray_erosion_rect(Hproc_handle proc_handle)
{
    return HCcv_gray_erosion_rect(proc_handle);
}

Herror Ccv_gray_dilation_rect(Hproc_handle proc_handle)
{
    return HCcv_gray_dilation_rect(proc_handle);
}

Herror Ccv_gray_opening_rect(Hproc_handle proc_handle)
{
    return HCcv_gray_opening_rect(proc_handle);
}

Herror Ccv_gray_closing_rect(Hproc_handle proc_handle)
{
    return HCcv_gray_closing_rect(proc_handle);
}

Herror Ccv_gray_erosion_circle(Hproc_handle proc_handle)
{
    return HCcv_gray_erosion_circle(proc_handle);
}

Herror Ccv_gray_dilation_circle(Hproc_handle proc_handle)
{
    return HCcv_gray_dilation_circle(proc_handle);
}

Herror Ccv_gray_opening_circle(Hproc_handle proc_handle)
{
    return HCcv_gray_opening_circle(proc_handle);
}

Herror Ccv_gray_closing_circle(Hproc_handle proc_handle)
{
    return HCcv_gray_closing_circle(proc_handle);
}

#pragma endregion

/* ---- 两步式拟合算子包装（2026-09-30，替代一步到位拟合族） ---- */
Herror CHcv_lm_create(Hproc_handle proc_handle)
{
    return Hcv_lm_create(proc_handle);
}

Herror CHcv_lm_fit(Hproc_handle proc_handle)
{
    return Hcv_lm_fit(proc_handle);
}

Herror CHcv_linear_create(Hproc_handle proc_handle)
{
    return Hcv_linear_create(proc_handle);
}

Herror CHcv_linear_fit(Hproc_handle proc_handle)
{
    return Hcv_linear_fit(proc_handle);
}

Herror CHcv_fit_clear(Hproc_handle proc_handle)
{
    return Hcv_fit_clear(proc_handle);
}

Herror CHcv_geom_create(Hproc_handle proc_handle)
{
    return Hcv_geom_create(proc_handle);
}

Herror CHcv_geom_fit(Hproc_handle proc_handle)
{
    return Hcv_geom_fit(proc_handle);
}

/* ============================================================
   Dict 模块：hdict_core（字典句柄） + hparams_core（json 参数树）
   ============================================================ */
Herror CHhdict_create(Hproc_handle proc_handle)
{
    return Hhdict_create(proc_handle);
}

Herror CHhdict_copy(Hproc_handle proc_handle)
{
    return Hhdict_copy(proc_handle);
}

Herror CHhdict_set_tuple(Hproc_handle proc_handle)
{
    return Hhdict_set_tuple(proc_handle);
}

Herror CHhdict_get_tuple(Hproc_handle proc_handle)
{
    return Hhdict_get_tuple(proc_handle);
}

Herror CHhdict_set_subdict(Hproc_handle proc_handle)
{
    return Hhdict_set_subdict(proc_handle);
}

Herror CHhdict_get_keys(Hproc_handle proc_handle)
{
    return Hhdict_get_keys(proc_handle);
}

Herror CHhdict_key_exists(Hproc_handle proc_handle)
{
    return Hhdict_key_exists(proc_handle);
}

Herror CHhdict_key_kind(Hproc_handle proc_handle)
{
    return Hhdict_key_kind(proc_handle);
}

Herror CHhdict_remove_key(Hproc_handle proc_handle)
{
    return Hhdict_remove_key(proc_handle);
}

Herror CHhdict_set_object(Hproc_handle proc_handle)
{
    return Hhdict_set_object(proc_handle);
}

Herror CHhdict_get_object(Hproc_handle proc_handle)
{
    return Hhdict_get_object(proc_handle);
}

/* ============================================================
   OpenVINO / YOLO26-seg 模块（原 Halcon_YouloBe 包并入）
   ============================================================ */
Herror CHopenvino_load_model(Hproc_handle proc_handle)
{
    return Hopenvino_load_model(proc_handle);
}

Herror CHyolo_seg_detect(Hproc_handle proc_handle)
{
    return Hyolo_seg_detect(proc_handle);
}

Herror CHsemseg_load_model(Hproc_handle proc_handle)
{
    return Hsemseg_load_model(proc_handle);
}

Herror CHsemseg_predict(Hproc_handle proc_handle)
{
    return Hsemseg_predict(proc_handle);
}

Herror CHparam_create(Hproc_handle proc_handle)
{
    return Hparam_create(proc_handle);
}

Herror CHload_param(Hproc_handle proc_handle)
{
    return Hload_param(proc_handle);
}

Herror CHparam_to_json(Hproc_handle proc_handle)
{
    return Hparam_to_json(proc_handle);
}

Herror CHjson_to_param(Hproc_handle proc_handle)
{
    return Hjson_to_param(proc_handle);
}

/* ============================================================
   ParmUI 模块：parm_ui（参数配置窗口，Dear ImGui + GLFW，独立 C 接口）
   ============================================================ */
Herror CHparm_ui_show(Hproc_handle proc_handle)
{
    return Hparm_ui_show(proc_handle);
}

/* ============================================================
   TensorRT / ResUNet34 语义分割模块（ONNX -> engine 编译缓存）
   ============================================================ */
Herror CHsemseg_trt_load_model(Hproc_handle proc_handle)
{
    return Hsemseg_trt_load_model(proc_handle);
}

Herror CHsemseg_trt_predict(Hproc_handle proc_handle)
{
    return Hsemseg_trt_predict(proc_handle);
}
