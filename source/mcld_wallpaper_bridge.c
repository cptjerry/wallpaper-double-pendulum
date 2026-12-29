#include "midpoint_combined_ld.h"
#include <math.h>
#include <string.h>

#ifdef __EMSCRIPTEN__
  #include <emscripten/emscripten.h>
#else
  #define EMSCRIPTEN_KEEPALIVE
#endif

enum {
    MCLD_STEP_LAGRANGE = 0,
    MCLD_STEP_HAMILTON_LEFT = 1,
    MCLD_STEP_HAMILTON_RIGHT = 2
};

enum {
    MCLD_INIT_PAIR = 0,
    MCLD_INIT_HAMILTON_LEFT = 1,
    MCLD_INIT_HAMILTON_RIGHT = 2
};

enum {
    MCLD_CFG_Y_PREV = 0,
    MCLD_CFG_Y_CUR = 1,
    MCLD_CFG_P_LEFT = 2,
    MCLD_CFG_P_RIGHT = 3,
    MCLD_RESTORE_Y = 4,
    MCLD_RESTORE_P = 5,
    MCLD_CFG_OMEGA = 6
};

enum {
    MCLD_FLAG_USE_CFG_OMEGA = 0
};

enum {
    MCLD_PERSIST_Y_CUR = 0,
    MCLD_PERSIST_P_NODE = 1,
    MCLD_PERSIST_TIME = 2,
    MCLD_PERSIST_ENERGY_CURRENT = 3
};

enum {
    MCLD_RESTORE_HEX_Y = 0,
    MCLD_RESTORE_HEX_P = 1
};

typedef struct {
    mcld_real sim_dt;
    mcld_real t;
    mcld_real params[11];
    mcld_solver_opts opts;

    int step_mode;
    int init_mode;
    int initialized;

    mcld_real cfg_y_prev[8];
    mcld_real cfg_y_cur[8];
    mcld_real cfg_p_left[6];
    mcld_real cfg_p_right[6];
    mcld_real cfg_omega[6];
    int cfg_use_omega;
    mcld_real restore_y[8];
    mcld_real restore_p[6];
    mcld_real restore_t;
    mcld_real restore_H;

    mcld_real y_prev[8];
    mcld_real y_cur[8];
    mcld_real p_node[6];
    mcld_real z_cur[6];

    int last_lib_rc;
    mcld_real last_best_residual;
    int last_niters;

    mcld_real geom[27];
    mcld_real l1_vis;
    mcld_real l2_vis;

    mcld_real initial_potential;
    mcld_real initial_energy;

    int have_previous;
    int right_bootstrap_pending;
} mcld_wallpaper_state;

static mcld_wallpaper_state G;


static int hex_nibble_value(int ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return 10 + (ch - 'a');
    if (ch >= 'A' && ch <= 'F') return 10 + (ch - 'A');
    return -1;
}

static void bytes_to_hex_local(const unsigned char *bytes, int nbytes, char *out) {
    static const char HEX_DIGITS[] = "0123456789abcdef";
    for (int i = 0; i < nbytes; ++i) {
        unsigned char b = bytes[i];
        out[2 * i + 0] = HEX_DIGITS[(b >> 4) & 0x0F];
        out[2 * i + 1] = HEX_DIGITS[b & 0x0F];
    }
    out[2 * nbytes] = '\0';
}

static int hex_to_bytes_local(const char *hex, unsigned char *out, int nbytes) {
    if (!hex) return 0;
    const size_t expected_len = (size_t)nbytes * 2u;
    if (strlen(hex) != expected_len) return 0;
    for (int i = 0; i < nbytes; ++i) {
        int hi = hex_nibble_value((unsigned char)hex[2 * i + 0]);
        int lo = hex_nibble_value((unsigned char)hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return 0;
        out[i] = (unsigned char)((hi << 4) | lo);
    }
    return 1;
}

static const char *real_to_hex_cstr_local(mcld_real value) {
    static char out[sizeof(mcld_real) * 2 + 1];
    unsigned char bytes[sizeof(mcld_real)];
    memcpy(bytes, &value, sizeof(bytes));
    bytes_to_hex_local(bytes, (int)sizeof(bytes), out);
    return out;
}

static int real_from_hex_cstr_local(const char *hex, mcld_real *out) {
    if (!out) return 0;
    unsigned char bytes[sizeof(mcld_real)];
    if (!hex_to_bytes_local(hex, bytes, (int)sizeof(bytes))) return 0;
    memcpy(out, bytes, sizeof(bytes));
    return 1;
}

static void q_normalize_to(const mcld_real q[4], mcld_real out[4]) {
    mcld_real n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (n2 < 1e-30L) {
        out[0] = 1.0L; out[1] = out[2] = out[3] = 0.0L; return;
    }
    mcld_real inv = 1.0L / sqrtl(n2);
    out[0] = q[0] * inv; out[1] = q[1] * inv; out[2] = q[2] * inv; out[3] = q[3] * inv;
}

static void q_to_R_inplace(const mcld_real q[4], mcld_real R[3][3]) {
    mcld_real qq[4];
    q_normalize_to(q, qq);
    mcld_real w = qq[0], x = qq[1], y = qq[2], z = qq[3];
    R[0][0] = 1 - 2*(y*y + z*z); R[0][1] = 2*(x*y - w*z); R[0][2] = 2*(x*z + w*y);
    R[1][0] = 2*(x*y + w*z);     R[1][1] = 1 - 2*(x*x + z*z); R[1][2] = 2*(y*z - w*x);
    R[2][0] = 2*(x*z - w*y);     R[2][1] = 2*(y*z + w*x);     R[2][2] = 1 - 2*(x*x + y*y);
}


static void set_identity_pose(mcld_real y[8]) {
    y[0] = 1.0L; y[1] = 0.0L; y[2] = 0.0L; y[3] = 0.0L;
    y[4] = 1.0L; y[5] = 0.0L; y[6] = 0.0L; y[7] = 0.0L;
}

static void reset_cfg_defaults(void) {
    memset(G.cfg_y_prev, 0, sizeof(G.cfg_y_prev));
    memset(G.cfg_y_cur, 0, sizeof(G.cfg_y_cur));
    memset(G.cfg_p_left, 0, sizeof(G.cfg_p_left));
    memset(G.cfg_p_right, 0, sizeof(G.cfg_p_right));
    memset(G.cfg_omega, 0, sizeof(G.cfg_omega));
    G.cfg_use_omega = 0;
    memset(G.restore_y, 0, sizeof(G.restore_y));
    memset(G.restore_p, 0, sizeof(G.restore_p));
    G.restore_t = 0.0L;
    G.restore_H = 0.0L;
    set_identity_pose(G.cfg_y_prev);
    set_identity_pose(G.cfg_y_cur);
}


static int finite_vector(const mcld_real *v, int n) {
    for (int i=0; i<n; ++i) if (!isfinite(v[i]) || !isfinite((double)v[i])) return 0;
    return 1;
}

static int valid_pose(const mcld_real y[8]) {
    if (!finite_vector(y,8)) return 0;
    for (int j=0; j<8; j+=4) {
        mcld_real n=0;
        for (int i=0;i<4;i++) n+=y[j+i]*y[j+i];
        if (fabsl(n-1)>1e-6L) return 0;
    }
    return 1;
}

// The HUD and snapshots refer to the same accepted node (q_k,p_k).
static mcld_real node_energy(mcld_real *potential) {
    mcld_real R1[3][3], R2[3][3], w[6];
    q_to_R_inplace(G.y_cur,R1);
    q_to_R_inplace(G.y_cur+4,R2);
    const mcld_real *v=G.params;
    mcld_real U=-v[10]*((v[2]*v[4]+v[3]*v[0])*R1[2][2]+v[3]*v[5]*R2[2][2]);
    if (potential) *potential=U;
    mcld_guess_increment(G.y_cur,G.p_node,1.0L,v,w);
    mcld_real kinetic=0;
    for(int i=0;i<6;i++) kinetic+=G.p_node[i]*w[i];
    return U+0.5L*kinetic;
}

static void compute_qerr_from_y(const mcld_real y[8], mcld_real *q1err, mcld_real *q2err, mcld_real *qmax) {
    mcld_real n1 = y[0]*y[0] + y[1]*y[1] + y[2]*y[2] + y[3]*y[3];
    mcld_real n2 = y[4]*y[4] + y[5]*y[5] + y[6]*y[6] + y[7]*y[7];
    mcld_real e1 = fabsl(n1 - 1.0L);
    mcld_real e2 = fabsl(n2 - 1.0L);
    if (q1err) *q1err = e1;
    if (q2err) *q2err = e2;
    if (qmax) *qmax = (e1 > e2 ? e1 : e2);
}

static void update_geometry(void) {
    mcld_real R1[3][3], R2[3][3];
    q_to_R_inplace(G.y_cur + 0, R1);
    q_to_R_inplace(G.y_cur + 4, R2);

    // Each R maps body to world. The rod points down along -R e3.
    mcld_real u1[3],v1[3],n1[3],u2[3],v2[3],n2[3];
    for(int i=0;i<3;i++) {
        u1[i]=R1[i][0]; v1[i]=R1[i][1]; n1[i]=-R1[i][2];
        u2[i]=R2[i][0]; v2[i]=R2[i][1]; n2[i]=-R2[i][2];
    }

    G.geom[0] = 0.0L; G.geom[1] = 0.0L; G.geom[2] = 0.0L;
    G.geom[3] = G.l1_vis * n1[0];
    G.geom[4] = G.l1_vis * n1[1];
    G.geom[5] = G.l1_vis * n1[2];
    G.geom[6] = G.geom[3] + G.l2_vis * n2[0];
    G.geom[7] = G.geom[4] + G.l2_vis * n2[1];
    G.geom[8] = G.geom[5] + G.l2_vis * n2[2];

    G.geom[9]  = n1[0]; G.geom[10] = n1[1]; G.geom[11] = n1[2];
    G.geom[12] = u1[0]; G.geom[13] = u1[1]; G.geom[14] = u1[2];
    G.geom[15] = v1[0]; G.geom[16] = v1[1]; G.geom[17] = v1[2];

    G.geom[18] = n2[0]; G.geom[19] = n2[1]; G.geom[20] = n2[2];
    G.geom[21] = u2[0]; G.geom[22] = u2[1]; G.geom[23] = u2[2];
    G.geom[24] = v2[0]; G.geom[25] = v2[1]; G.geom[26] = v2[2];
}

static int initialize_state(int restore) {
    const mcld_real *y=restore ? G.restore_y : G.cfg_y_cur;
    const mcld_real *v=G.params;
    const mcld_real a1=v[2]*v[4]*v[4]+v[3]*v[0]*v[0]+v[6];
    const mcld_real a2=v[3]*v[5]*v[5]+v[7], c=v[3]*v[0]*v[5];
    if (!valid_pose(y) || !finite_vector(v,11) || !(a1>0 && a2>0 && a1*a2>c*c)
        || v[8]<0 || v[9]<0 || !isfinite(G.sim_dt) || !isfinite(G.opts.tol)) return 2;
    mcld_real p[6];
    int have_previous=0, need_right=0;
    if (restore) {
        if (!isfinite(G.restore_t) || G.restore_t<0 || !isfinite(G.restore_H)) return 2;
        memcpy(p,G.restore_p,sizeof(p));
        // A t=0 explicit right boundary still needs its first inversion.
        need_right=G.restore_t==0 && G.init_mode==MCLD_INIT_HAMILTON_RIGHT && !G.cfg_use_omega;
    } else if (G.init_mode==MCLD_INIT_PAIR) {
        if (!valid_pose(G.cfg_y_prev)) return 2;
        mcld_pair_momentum(G.cfg_y_prev,y,G.sim_dt,v,p);
        have_previous=1;
    } else if (G.cfg_use_omega) {
        // An instantaneous body velocity determines the momentum at q0.
        mcld_body_momentum(y,G.cfg_omega,v,p);
    } else if (G.init_mode==MCLD_INIT_HAMILTON_RIGHT) {
        memcpy(p,G.cfg_p_right,sizeof(p));
        need_right=1;
    } else {
        memcpy(p,G.cfg_p_left,sizeof(p));
    }
    if (!finite_vector(p,6)) return 2;
    memcpy(G.y_cur,y,sizeof(G.y_cur));
    memcpy(G.y_prev,have_previous ? G.cfg_y_prev : y,sizeof(G.y_prev));
    memcpy(G.p_node,p,sizeof(p));
    memset(G.z_cur,0,sizeof(G.z_cur));
    G.have_previous=have_previous;
    G.right_bootstrap_pending=need_right;
    G.t=restore ? G.restore_t : 0;
    G.last_lib_rc=1;
    G.last_best_residual=0;
    G.last_niters=0;
    G.initial_energy=node_energy(&G.initial_potential);
    G.initialized=isfinite(G.initial_energy);
    update_geometry();
    return G.initialized ? 0 : 2;
}

// Scratch space for the standalone WebAssembly loader's two string arguments.
#if defined(__wasm__) && !defined(__EMSCRIPTEN__)
EMSCRIPTEN_KEEPALIVE
char *mcld_wallpaper_hex_argument(int which) {
    static char args[2][sizeof(mcld_real)*2+1];
    return args[which==1];
}
#endif

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_init_default(double sim_dt) {
    memset(&G, 0, sizeof(G));
    G.sim_dt = (mcld_real)sim_dt;
    mcld_default_params(G.params, 0.003L, 0.001L);
    mcld_default_solver_opts(&G.opts);
    G.l1_vis = G.params[0];
    G.l2_vis = G.params[1];
    G.step_mode = MCLD_STEP_HAMILTON_LEFT;
    G.init_mode = MCLD_INIT_HAMILTON_LEFT;
    reset_cfg_defaults();
    return initialize_state(0);
}

EMSCRIPTEN_KEEPALIVE
void mcld_wallpaper_configure(int step_mode, int init_mode, double sim_dt, int max_iter, double tol, double beta) {
    if (step_mode >= MCLD_STEP_LAGRANGE && step_mode <= MCLD_STEP_HAMILTON_RIGHT) G.step_mode = step_mode;
    if (init_mode >= MCLD_INIT_PAIR && init_mode <= MCLD_INIT_HAMILTON_RIGHT) G.init_mode = init_mode;
    if (sim_dt > 0.0) G.sim_dt = (mcld_real)sim_dt;
    if (max_iter > 0) G.opts.max_iter = max_iter;
    if (tol > 0.0) G.opts.tol = (mcld_real)tol;
    G.opts.beta = (mcld_real)beta;
}

EMSCRIPTEN_KEEPALIVE
void mcld_wallpaper_config_set_real(int slot, int idx, double value) {
    mcld_real v = (mcld_real)value;
    if (slot == MCLD_CFG_Y_PREV && idx >= 0 && idx < 8) G.cfg_y_prev[idx] = v;
    else if (slot == MCLD_CFG_Y_CUR && idx >= 0 && idx < 8) G.cfg_y_cur[idx] = v;
    else if (slot == MCLD_CFG_P_LEFT && idx >= 0 && idx < 6) G.cfg_p_left[idx] = v;
    else if (slot == MCLD_CFG_P_RIGHT && idx >= 0 && idx < 6) G.cfg_p_right[idx] = v;
    else if (slot == MCLD_CFG_OMEGA && idx >= 0 && idx < 6) G.cfg_omega[idx] = v;
    else if (slot == MCLD_RESTORE_Y && idx >= 0 && idx < 8) G.restore_y[idx] = v;
    else if (slot == MCLD_RESTORE_P && idx >= 0 && idx < 6) G.restore_p[idx] = v;
}

EMSCRIPTEN_KEEPALIVE
void mcld_wallpaper_param_set(int idx, double value) {
    if (idx < 0 || idx >= 11) return;
    G.params[idx] = (mcld_real)value;
}

EMSCRIPTEN_KEEPALIVE
void mcld_wallpaper_config_set_int(int key, int value) {
    if (key == MCLD_FLAG_USE_CFG_OMEGA) G.cfg_use_omega = (value != 0);
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_apply_init(void) {
    return initialize_state(0);
}

EMSCRIPTEN_KEEPALIVE
void mcld_wallpaper_restore_meta(double t, double H) {
    G.restore_t = (mcld_real)t;
    G.restore_H = (mcld_real)H;
}


EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_real_byte_size(void) {
    return (int)sizeof(mcld_real);
}

EMSCRIPTEN_KEEPALIVE
const char *mcld_wallpaper_persist_get_hex(int slot, int idx) {
    static const char EMPTY[] = "";
    if (slot == MCLD_PERSIST_Y_CUR) {
        if (idx < 0 || idx >= 8) return EMPTY;
        return real_to_hex_cstr_local(G.y_cur[idx]);
    }
    if (slot == MCLD_PERSIST_P_NODE) {
        if (idx < 0 || idx >= 6) return EMPTY;
        return real_to_hex_cstr_local(G.p_node[idx]);
    }
    if (slot == MCLD_PERSIST_TIME) {
        return real_to_hex_cstr_local(G.t);
    }
    if (slot == MCLD_PERSIST_ENERGY_CURRENT) {
        return real_to_hex_cstr_local(node_energy(NULL));
    }
    return EMPTY;
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_restore_set_hex(int slot, int idx, const char *hex) {
    mcld_real value = 0.0L;
    if (!real_from_hex_cstr_local(hex, &value)) return 0;
    if (slot == MCLD_RESTORE_HEX_Y) {
        if (idx < 0 || idx >= 8) return 0;
        G.restore_y[idx] = value;
        return 1;
    }
    if (slot == MCLD_RESTORE_HEX_P) {
        if (idx < 0 || idx >= 6) return 0;
        G.restore_p[idx] = value;
        return 1;
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_restore_meta_hex(const char *t_hex, const char *H_hex) {
    mcld_real t_val = 0.0L;
    mcld_real H_val = 0.0L;
    if (!real_from_hex_cstr_local(t_hex, &t_val)) return 0;
    if (!real_from_hex_cstr_local(H_hex, &H_val)) return 0;
    G.restore_t = t_val;
    G.restore_H = H_val;
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_apply_restore(void) {
    return initialize_state(1);
}

EMSCRIPTEN_KEEPALIVE
void mcld_wallpaper_set_visual_lengths(double l1, double l2) {
    G.l1_vis = (mcld_real)l1;
    G.l2_vis = (mcld_real)l2;
    update_geometry();
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_step_n(int n) {
    if (!G.initialized) return 2;
    if (n < 1) return 0;

    // Atomic per step. A rejected step can only change diagnostics. When n>1
    // any already accepted prefix remains committed, with matching geometry.
    for (int i=0; i<n; ++i) {
        mcld_real y[8], p[6], z[6], residual=INFINITY;
        const mcld_real next_t=G.t+G.sim_dt;
        int nit=0, ok;
        if (G.right_bootstrap_pending) {
            ok=mcld_hamilton_step_from_right(G.y_cur,G.p_node,G.sim_dt,G.params,
                                              &G.opts,y,p,z,&residual,&nit);
        } else if (G.step_mode==MCLD_STEP_LAGRANGE && G.have_previous) {
            ok=mcld_legendre_step_from_pair(G.y_prev,G.y_cur,G.sim_dt,G.params,
                                             &G.opts,y,z,p,&residual,&nit);
        } else {
            ok=mcld_hamilton_step_from_left(G.y_cur,G.p_node,G.sim_dt,G.params,
                                             &G.opts,y,p,z,&residual,&nit);
        }
        G.last_niters=nit;
        G.last_best_residual=residual;
        G.last_lib_rc=ok && isfinite(residual) && residual<=G.opts.tol &&
            valid_pose(y) && finite_vector(p,6) && finite_vector(z,6) &&
            isfinite((double)next_t) && next_t>G.t;
        if (!G.last_lib_rc) {
            if (i>0) update_geometry();
            return 1;
        }
        memcpy(G.y_prev,G.y_cur,sizeof(G.y_prev));
        memcpy(G.y_cur,y,sizeof(y));
        memcpy(G.p_node,p,sizeof(p));
        memcpy(G.z_cur,z,sizeof(z));
        G.t=next_t;
        G.have_previous=1;
        G.right_bootstrap_pending=0;
    }
    update_geometry();
    return 0;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_geometry_at(int idx) {
    if (idx < 0 || idx >= 27) return 0.0;
    return (double)G.geom[idx];
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_time(void) {
    return (double)G.t;
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_get_last_lib_rc(void) {
    return G.last_lib_rc;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_last_residual(void) {
    return (double)G.last_best_residual;
}

EMSCRIPTEN_KEEPALIVE
int mcld_wallpaper_get_last_niters(void) {
    return G.last_niters;
}


EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_y_at(int idx) {
    if (idx < 0 || idx >= 8) return 0.0;
    return (double)G.y_cur[idx];
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_z_at(int idx) {
    if (idx < 0 || idx >= 6) return 0.0;
    return (double)G.z_cur[idx];
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_p_at(int idx) {
    if (idx < 0 || idx >= 6) return 0.0;
    return (double)G.p_node[idx];
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_potential_current(void) {
    mcld_real U;
    node_energy(&U);
    return (double)U;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_energy_current(void) {
    return (double)node_energy(NULL);
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_potential_initial(void) {
    return (double)G.initial_potential;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_energy_initial(void) {
    return (double)G.initial_energy;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_qerr(void) {
    mcld_real qmax = 0.0L;
    compute_qerr_from_y(G.y_cur, NULL, NULL, &qmax);
    return (double)qmax;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_q1err(void) {
    mcld_real q1 = 0.0L;
    compute_qerr_from_y(G.y_cur, &q1, NULL, NULL);
    return (double)q1;
}

EMSCRIPTEN_KEEPALIVE
double mcld_wallpaper_get_q2err(void) {
    mcld_real q2 = 0.0L;
    compute_qerr_from_y(G.y_cur, NULL, &q2, NULL);
    return (double)q2;
}
