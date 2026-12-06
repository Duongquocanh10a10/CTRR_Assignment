#!/bin/bash
# Cách dùng:
#   ./tests/run_tests.sh 1             → chạy tất cả test của Task 1
#   ./tests/run_tests.sh 1 01_sample   → chỉ chạy test bắt đầu bằng "01_sample"
t=$1
name=$2

GREEN='\033[0;32m'; RED='\033[0;31m'; NC='\033[0m'

mkdir -p build
g++ -std=c++14 -Wall -Wextra "tests_new/test_task$t.cpp" submission/PathNode.cpp submission/Algo.cpp \
    -o "build/t$t" || { echo -e "${RED}BIEN DICH LOI${NC}"; exit 1; }

pass=0; fail=0
for f in tests_new/task$t/${name}*.in; do
    [ -e "$f" ] || { echo "Khong tim thay file .in nao trong tests_new/task$t/"; exit 1; }
    test_name=$(basename "$f" .in)
    expected="${f%.in}.out"

    "./build/t$t" < "$f" > build/actual.txt 2> build/stderr.txt
    code=$?

    if [ $code -ne 0 ]; then
        echo -e "${RED}[FAIL]${NC} $test_name  (chuong trinh bi loi, ma thoat $code)"
        fail=$((fail+1))
    elif diff -q --strip-trailing-cr build/actual.txt "$expected" > /dev/null; then
        echo -e "${GREEN}[PASS]${NC} $test_name"
        pass=$((pass+1))
    else
        echo -e "${RED}[FAIL]${NC} $test_name"
        echo "       (< = code cua ban, > = dap an)"
        diff --strip-trailing-cr build/actual.txt "$expected" | head -n 10 | sed 's/^/       /'
        fail=$((fail+1))
    fi
done

echo "------------------------------"
if [ $fail -eq 0 ]; then
    echo -e "${GREEN}Task $t: $pass/$((pass+fail)) test PASS${NC}"
else
    echo -e "${RED}Task $t: $pass pass, $fail FAIL (tong $((pass+fail)))${NC}"
fi
[ $fail -eq 0 ]