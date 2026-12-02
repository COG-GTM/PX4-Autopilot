#!/usr/bin/env python3

"""
Converts IP address given in decimal dot notation to int32 to be used in UXRCE_DDS_CFG parameter
and vice-versa

@author: Beniamino Pozzan (beniamino.pozzan@phd.unipd.it)
"""


import argparse

OCTET_MAX = 0xff
UINT32_MAX = 0xffffffff
INT32_MIN = -0x80000000
INT32_SIGN_BIT = 0x80000000
UINT32_MODULUS = 0x100000000


def ip_to_int32(ip_str):
    try:
        ip_parts = [int(x) for x in ip_str.split('.')]
    except ValueError:
        raise ValueError("Not a valid IP")
    if( len(ip_parts)!=4 ):
        raise ValueError("Not a valid IP")
    if( not all(0 <= x <= OCTET_MAX for x in ip_parts) ):
        raise ValueError("Not a valid IP")

    ip = (ip_parts[0]<<24) + (ip_parts[1]<<16) + (ip_parts[2]<<8) + ip_parts[3]

    if(ip & INT32_SIGN_BIT):
        ip = ip - UINT32_MODULUS

    return ip


def int32_to_ip(int_str):
    try:
        ip = int(int_str)
    except ValueError:
        raise ValueError("Not a valid IP")
    if( not INT32_MIN <= ip <= UINT32_MAX ):
        raise ValueError("Not a valid IP")
    if(ip < 0):
        ip = ip + UINT32_MODULUS
    return '{}.{}.{}.{}'.format(ip>>24, (ip>>16)&OCTET_MAX, (ip>>8)&OCTET_MAX, ip&OCTET_MAX)


def main():
    parser = argparse.ArgumentParser(
        prog = 'convert_ip',
        description = 'converts IP to int32 and viceversa'
        )
    parser.add_argument('input',
                        type=str,
                        help='IP address to convert')
    parser.add_argument('-r','--reverse',
                        action='store_true',
                        help='converts from int32 to dot decimal')

    args = parser.parse_args()

    if( args.reverse ):
        print(int32_to_ip(args.input))
    else:
        print(ip_to_int32(args.input))


if __name__ == '__main__':
    main()
