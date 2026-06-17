#/bin/bash

# Usage:
# ./init_raw_yuv_cameras.sh <channel>
#
# <channel> : [0x1|0x2|0x3]

if [[ "$#" -ne 1 ]]
then
    echo "Usage: ./init_raw_yuv_cameras.sh <channel>"
    echo ""
    echo "<channel> : [0x1|0x2|0x3]"
    exit 1
fi

if [[ "$1" == "0x3" ]]
then
    #echo "plf+loader -c ../plf_vip_ppi_raw12_yuv422/i2c_logging.xml"
    plf+loader -c /run/media/mmcblk0p1/plf_vip_ppi_raw12_yuv422/i2c_logging.xml

elif [[ "$1" == "0x1" ]]
then
    echo "ERROR: Channel 1 - not implemented yet."

elif [[ "$1" == "0x2" ]]
then
    echo "ERROR: Channel 2 - not implemented yet."
else
    echo "Wrong argument."
fi
