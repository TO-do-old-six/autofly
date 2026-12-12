#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""EuRoC 真值 csv -> txt 的转换小工具（benchmark 用，非飞行链路）。

用法::

    python3 csv_convert.py <输入 csv> [输出 txt]

不传参数时读取当前目录下的 data.csv，输出 data.txt。
"""
import csv
import os
import sys


def main(argv):
    src = argv[1] if len(argv) > 1 else os.path.join(os.getcwd(), 'data.csv')
    dst = argv[2] if len(argv) > 2 else os.path.splitext(src)[0] + '.txt'
    if not os.path.isfile(src):
        sys.stderr.write('找不到输入文件: %s\n' % src)
        return 1
    with open(dst, 'w') as txt_f:
        with open(src) as f:
            for row in csv.reader(f):
                if not row or not row[0].strip()[:1].lstrip('-').isdigit():
                    continue          # 跳过表头
                txt_f.write('%lf\n' % (float(row[0]) / 1000000000.0))
    print('已写出 %s' % dst)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
