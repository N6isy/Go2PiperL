// SPDX-License-Identifier: GPL-2.0-only
// RFC 3610 packet vector 1. No hardware, Wi-Fi, or robot commands.
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <crypto/aead.h>
#include <crypto/algapi.h>

static int __init go2_ccm_test(void)
{
	static const u8 key[] = {
		0xc0,0xc1,0xc2,0xc3,0xc4,0xc5,0xc6,0xc7,
		0xc8,0xc9,0xca,0xcb,0xcc,0xcd,0xce,0xcf };
	static const u8 initial_iv[] = {
		1,0,0,0,3,2,1,0,0xa0,0xa1,0xa2,0xa3,0xa4,0xa5,0,0 };
	static const u8 expected[] = {
		0,1,2,3,4,5,6,7,
		0x58,0x8c,0x97,0x9a,0x61,0xc6,0x63,0xd2,
		0xf0,0x66,0xd0,0xc2,0xc0,0xf9,0x89,0x80,
		0x6d,0x5f,0x6b,0x61,0xda,0xc3,0x84,0x17,
		0xe8,0xd1,0x2c,0xfd,0xf9,0x26,0xe0 };
	struct crypto_aead *tfm;
	struct aead_request *req;
	struct scatterlist sg;
	u8 *data, iv[16];
	int i, ret;

	/* Verify the default allocation, not just an explicitly named CPU driver. */
	tfm = crypto_alloc_aead("ccm(aes)", 0, 0);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);
	if (strcmp(crypto_tfm_alg_driver_name(crypto_aead_tfm(tfm)), "ccm-aes-ce")) {
		pr_err("GO2_CCM_SELFTEST refused: default is not CPU CCM\n");
		ret = -EINVAL;
		goto free_tfm;
	}
	req = aead_request_alloc(tfm, GFP_KERNEL);
	if (!req) {
		ret = -ENOMEM;
		goto free_tfm;
	}
	data = kmalloc(sizeof(expected), GFP_KERNEL);
	if (!data) {
		ret = -ENOMEM;
		goto free_req;
	}
	ret = crypto_aead_setkey(tfm, key, sizeof(key));
	if (ret) goto free_data;
	ret = crypto_aead_setauthsize(tfm, 8);
	if (ret) goto free_data;
	for (i = 0; i < 31; i++) data[i] = i;
	memset(data + 31, 0, 8);
	memcpy(iv, initial_iv, sizeof(iv));
	sg_init_one(&sg, data, sizeof(expected));
	aead_request_set_callback(req, 0, NULL, NULL);
	aead_request_set_ad(req, 8);
	aead_request_set_crypt(req, &sg, &sg, 23, iv);
	ret = crypto_aead_encrypt(req);
	if (ret) goto free_data;
	if (crypto_memneq(data, expected, sizeof(expected))) {
		ret = -EINVAL;
		goto free_data;
	}
	memcpy(iv, initial_iv, sizeof(iv));
	aead_request_set_crypt(req, &sg, &sg, 31, iv);
	ret = crypto_aead_decrypt(req);
	if (ret) goto free_data;
	for (i = 0; i < 31; i++) {
		if (data[i] != i) {
			ret = -EINVAL;
			goto free_data;
		}
	}
	memcpy(data, expected, sizeof(expected));
	data[sizeof(expected) - 1] ^= 1;
	memcpy(iv, initial_iv, sizeof(iv));
	ret = crypto_aead_decrypt(req);
	if (ret != -EBADMSG) {
		ret = -EINVAL;
		goto free_data;
	}
	pr_info("GO2_CCM_SELFTEST PASS: default CPU CCM, RFC3610 encrypt/decrypt, tamper rejected\n");
	ret = 0;
free_data:
	kfree_sensitive(data);
free_req:
	aead_request_free(req);
free_tfm:
	crypto_free_aead(tfm);
	return ret;
}

static void __exit go2_ccm_exit(void) {}
module_init(go2_ccm_test);
module_exit(go2_ccm_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Go2 temporary CPU CCM known-answer test; no robot control");
