# 검증 문서 변경 보호 — 관리자 설정 필요
AGENTS.md와 .github/CODEOWNERS는 에이전트 지침 및 코드 소유권 선언이다. 두 파일만으로 GPT의 쓰기 권한을 차단하지 못한다. 동일 GitHub 계정/앱 권한을 공유하는 제작·검증 GPT는 GitHub에서 동일 행위자로 보일 수 있다.
1. 저장소 소유자가 Settings → Rules → Rulesets 또는 Branches → Branch protection에서 main에 활성 보호 규칙 설정.
2. PR 필수, 코드 소유자 승인 필수, 최신 변경 이후 승인 요구/오래된 승인 무효화, force push와 삭제 차단, 가능하면 bypass 없음(관리자 포함), 필요한 상태 검사 활성화. 전체 저장소의 작업 흐름이 바뀌므로 소유자 확인 후 적용.
3. 별도의 검증자/사람 계정을 보호 경로 CODEOWNERS로 설정하고 제작 계정과 분리. 제작 에이전트에 관리자 권한이나 보호 우회 권한을 주지 않는다. 같은 계정으로 승인/수정을 모두 수행하지 않는다. 현재 CODEOWNERS는 확인 가능한 소유자 @nahee2345를 임시 소유자로 지정했다.
4. 보호된 문서의 변경은 검증자 승인 PR로만. 강한 격리가 필요하면 별도 검증 전용 저장소(제작 앱 read-only 또는 접근 금지)와 승인된 commit SHA를 참조. 기존 보고서는 append-only 관례로 보존.
5. 검증: 제작 계정으로 보호 경로 변경 PR이 승인 없이 병합되지 않는지 및 직접 push가 거부되는지 실제 시험. 보호 설정 자체에 대한 관리자 권한 분리 확인.
현재 조회 결과 2026-12-09: rulesets [] 반환, branch protection 조회는 연결 앱 권한 403. 현재 연결 도구에는 ruleset/branch protection 변경 기능 없음. 따라서 강제 보호는 미설정/미확인 상태이며 지침과 CODEOWNERS만 등록. 실제 변경 차단이라고 주장하지 않는다.
참고: https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/about-code-owners
