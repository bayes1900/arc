/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * Licensed under the 2-Clause BSD License.
 */

#ifndef uam_mpc_underactuated_CONSTRAINTS
#define uam_mpc_underactuated_CONSTRAINTS

#ifdef __cplusplus
extern "C" {
#endif









int uam_mpc_underactuated_constr_h_fun_jac_uxt_zt(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int uam_mpc_underactuated_constr_h_fun_jac_uxt_zt_work(int *, int *, int *, int *);
const int *uam_mpc_underactuated_constr_h_fun_jac_uxt_zt_sparsity_in(int);
const int *uam_mpc_underactuated_constr_h_fun_jac_uxt_zt_sparsity_out(int);
int uam_mpc_underactuated_constr_h_fun_jac_uxt_zt_n_in(void);
int uam_mpc_underactuated_constr_h_fun_jac_uxt_zt_n_out(void);

int uam_mpc_underactuated_constr_h_fun(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int uam_mpc_underactuated_constr_h_fun_work(int *, int *, int *, int *);
const int *uam_mpc_underactuated_constr_h_fun_sparsity_in(int);
const int *uam_mpc_underactuated_constr_h_fun_sparsity_out(int);
int uam_mpc_underactuated_constr_h_fun_n_in(void);
int uam_mpc_underactuated_constr_h_fun_n_out(void);














int uam_mpc_underactuated_constr_h_e_fun_jac_uxt_zt(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int uam_mpc_underactuated_constr_h_e_fun_jac_uxt_zt_work(int *, int *, int *, int *);
const int *uam_mpc_underactuated_constr_h_e_fun_jac_uxt_zt_sparsity_in(int);
const int *uam_mpc_underactuated_constr_h_e_fun_jac_uxt_zt_sparsity_out(int);
int uam_mpc_underactuated_constr_h_e_fun_jac_uxt_zt_n_in(void);
int uam_mpc_underactuated_constr_h_e_fun_jac_uxt_zt_n_out(void);

int uam_mpc_underactuated_constr_h_e_fun(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int uam_mpc_underactuated_constr_h_e_fun_work(int *, int *, int *, int *);
const int *uam_mpc_underactuated_constr_h_e_fun_sparsity_in(int);
const int *uam_mpc_underactuated_constr_h_e_fun_sparsity_out(int);
int uam_mpc_underactuated_constr_h_e_fun_n_in(void);
int uam_mpc_underactuated_constr_h_e_fun_n_out(void);











#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // uam_mpc_underactuated_CONSTRAINTS
