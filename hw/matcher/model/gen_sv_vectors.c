/*
 * gen_sv_vectors.c - Generate pure-hex stimulus/expected vectors from a
 * binary EuRoC ORB-SLAM3 pair (.bin) so tb_orb_match_sv.sv can verify
 * orb_match_top bit-for-bit in simulators without DPI-C (e.g. Icarus Verilog).
 *
 * Usage:
 *   gen_sv_vectors <pair.bin> <outdir> [max_queries=200]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "orb_match.h"
#include "orb_host.h"

int main(int argc, char **argv)
{
    const char *pair_path = (argc > 1) ? argv[1] : "data/mh01_300_1.bin";
    const char *outdir    = (argc > 2) ? argv[2] : ".";
    const int   max_q     = (argc > 3) ? atoi(argv[3]) : 200;

    orb_pair pair;
    orb_job  job;
    if (orb_pair_load(pair_path, &pair) != 0)
        return 1;
    if (orb_prepare_init(&pair, &job) != 0) {
        orb_pair_free(&pair);
        return 1;
    }

    uint16_t lim[ORB_RATIO_LIM_LEN];
    orb_ratio_table(0.9f, lim);

    int32_t *m_ref = malloc(sizeof(int32_t) * (job.n_query ? job.n_query : 1));
    int32_t *d_ref = malloc(sizeof(int32_t) * (job.n_query ? job.n_query : 1));
    if (!m_ref || !d_ref) {
        fprintf(stderr, "out of memory\n");
        free(m_ref);
        free(d_ref);
        orb_job_free(&job);
        orb_pair_free(&pair);
        return 1;
    }

    const int th_dist      = ORB_TH_LOW;
    const int one_to_one   = 1;
    const int check_orient = 1;
    const int nq           = (max_q > 0 && max_q < job.n_query) ? max_q : job.n_query;
    const int q_off        = job.n_query - nq;
    int nm_ref = orb_match_ref(job.t_desc, job.t_meta, job.n_train,
                               job.q_desc + ORB_DESC_WORDS * q_off,
                               job.q_meta + 2 * q_off, nq,
                               th_dist, lim, one_to_one, check_orient,
                               m_ref, d_ref);

    int same = 0, diff = 0;
    for (int i = 0; i < nq; i++) {
        int a = (m_ref[i] >= 0) ? job.perm[m_ref[i]] : -1;
        if (a == pair.m12[q_off + i])
            same += (a >= 0);
        else
            diff++;
    }
    if (nq == job.n_query && (diff != 0 || nm_ref != pair.nm_orbslam)) {
        fprintf(stderr, "Golden mismatch vs ORB-SLAM3: nm_ref=%d pair=%d diff=%d\n",
                nm_ref, pair.nm_orbslam, diff);
        free(m_ref);
        free(d_ref);
        orb_job_free(&job);
        orb_pair_free(&pair);
        return 1;
    }

    const int stream_len = ORB_RATIO_LIM_LEN + 5 * job.n_train + 6 * nq;
    char path_buf[1024];

    snprintf(path_buf, sizeof(path_buf), "%s/sv_eu_cfg.hex", outdir);
    FILE *fc = fopen(path_buf, "w");
    if (!fc) { perror(path_buf); return 1; }
    fprintf(fc, "%08x\n%08x\n%08x\n%08x\n%08x\n%08x\n",
            (uint32_t)job.n_train,
            (uint32_t)nq,
            (uint32_t)th_dist,
            (uint32_t)(one_to_one | (check_orient << 1)),
            (uint32_t)stream_len,
            (uint32_t)nm_ref);
    fclose(fc);

    snprintf(path_buf, sizeof(path_buf), "%s/sv_eu_stream.hex", outdir);
    FILE *fs = fopen(path_buf, "w");
    if (!fs) { perror(path_buf); return 1; }
    for (int s = 0; s < ORB_RATIO_LIM_LEN; s++)
        fprintf(fs, "%016llx\n", (unsigned long long)lim[s]);
    for (int j = 0; j < job.n_train; j++) {
        for (int w = 0; w < ORB_DESC_WORDS; w++)
            fprintf(fs, "%016llx\n", (unsigned long long)job.t_desc[ORB_DESC_WORDS * j + w]);
        fprintf(fs, "%016llx\n", (unsigned long long)job.t_meta[j]);
    }
    for (int i = 0; i < nq; i++) {
        const int qi = q_off + i;
        for (int w = 0; w < ORB_DESC_WORDS; w++)
            fprintf(fs, "%016llx\n", (unsigned long long)job.q_desc[ORB_DESC_WORDS * qi + w]);
        fprintf(fs, "%016llx\n", (unsigned long long)job.q_meta[2 * qi]);
        fprintf(fs, "%016llx\n", (unsigned long long)job.q_meta[2 * qi + 1]);
    }
    fclose(fs);

    snprintf(path_buf, sizeof(path_buf), "%s/sv_eu_expected.hex", outdir);
    FILE *fe = fopen(path_buf, "w");
    if (!fe) { perror(path_buf); return 1; }
    for (int i = 0; i < nq; i++) {
        uint32_t word = ((uint32_t)(d_ref[i] & 0xFFFF) << 16) | ((uint32_t)m_ref[i] & 0xFFFFu);
        fprintf(fe, "%08x\n", word);
    }
    fclose(fe);

    printf("gen_sv_vectors: %s -> nt=%d nq=%d stream=%d nm_ref=%d (identical=%d to ORB-SLAM3)\n",
           pair_path, job.n_train, nq, stream_len, nm_ref, same);

    free(m_ref);
    free(d_ref);
    orb_job_free(&job);
    orb_pair_free(&pair);
    return 0;
}
