#include <iostream>
#include <fstream>
#include <cstring>
#include <climits>
#include <sstream>
#include <string>
using namespace std;

//=====2 栈：行为栈，动作撤销重做=====
#define MAX_STACK_SIZE 100
enum RobotAction {ACT_FORWARD, ACT_BACK, ACT_TURN_LEFT, ACT_TURN_RIGHT};
const char* actionName[] = {"Forward","Back","Turn Left","Turn Right"};

struct ActionStack{
    RobotAction undoStack[MAX_STACK_SIZE];
    RobotAction redoStack[MAX_STACK_SIZE];
    int undoTop;
    int redoTop;
    ActionStack(){undoTop=-1;redoTop=-1;}
};

bool doAction(ActionStack &s, RobotAction act){
    if(s.undoTop >= MAX_STACK_SIZE-1) return false;
    s.undoStack[++s.undoTop]=act;
    s.redoTop=-1;
    cout<<"[Execute Action] "<<actionName[act]<<endl;
    return true;
}
bool undoAction(ActionStack &s){
    if(s.undoTop<0){cout<<"Undo stack empty"<<endl;return false;}
    RobotAction act = s.undoStack[s.undoTop--];
    s.redoStack[++s.redoTop]=act;
    cout<<"[Undo Action] "<<actionName[act]<<endl;
    return true;
}
bool redoAction(ActionStack &s){
    if(s.redoTop<0){cout<<"Redo stack empty"<<endl;return false;}
    RobotAction act = s.redoStack[s.redoTop--];
    s.undoStack[++s.undoTop]=act;
    cout<<"[Redo Action] "<<actionName[act]<<endl;
    return true;
}

void testStackFile(const char* filename){
    ifstream fin(filename);
    if(!fin){cout<<"Cannot open "<<filename<<endl;return;}
    ActionStack st;
    int op;
    while(fin>>op){
        if(op==-1) undoAction(st);
        else if(op==-2) redoAction(st);
        else if(op>=0&&op<=3) doAction(st,(RobotAction)op);
    }
    fin.close();
}

//=====4 串：串口指令解析=====
#define BUF_LEN 256
struct SerialParser{
    char recvBuf[BUF_LEN];
    int idx;
    SerialParser(){memset(recvBuf,0,BUF_LEN);idx=0;}
};

int feedByte(SerialParser &p, char ch, char outCmd[BUF_LEN]){
    if(ch=='#'){memset(p.recvBuf,0,BUF_LEN);p.idx=0;return 0;}
    if(ch==';'){strcpy(outCmd,p.recvBuf);p.idx=0;return 1;}
    if(p.idx<BUF_LEN-1) p.recvBuf[p.idx++]=ch;
    return 0;
}

void testSerialFile(const char* filename){
    ifstream fin(filename,ios::binary);
    if(!fin){cout<<"Cannot open "<<filename<<endl;return;}
    SerialParser parser;
    char output[BUF_LEN];
    char ch;
    while(fin.get(ch)){
        if(feedByte(parser,ch,output)){
            cout<<"Parsed command: "<<output<<endl;
        }
    }
    fin.close();
}
//=====6 Dijkstra路径规划=====
#define INF INT_MAX
#define MAP_W 10
#define MAP_H 10
int grid[MAP_H][MAP_W];
int dx[]={0,0,-1,1};
int dy[]={-1,1,0,0};

struct DijkstraCtx{
    int dist[MAP_H*MAP_W];
    int prev[MAP_H*MAP_W];
    int visited[MAP_H*MAP_W];
    DijkstraCtx(){
        for(int i=0;i<MAP_H*MAP_W;i++){
            dist[i]=INF;prev[i]=-1;visited[i]=0;
        }
    }
};

int pos2id(int x,int y){return y*MAP_W+x;}
void id2pos(int id,int &x,int &y){x=id%MAP_W;y=id/MAP_W;}

void dijkstra(DijkstraCtx &ctx,int sx,int sy){
    int startId = pos2id(sx,sy);
    ctx.dist[startId]=0;
    int total = MAP_H*MAP_W;
    for(int cnt=0;cnt<total;cnt++){
        int minId=-1;int minVal=INF;
        for(int i=0;i<total;i++){
            if(!ctx.visited[i] && ctx.dist[i]<minVal){
                minVal=ctx.dist[i];minId=i;
            }
        }
        if(minId==-1)break;
        ctx.visited[minId]=1;
        int cx,cy; id2pos(minId,cx,cy);
        for(int d=0;d<4;d++){
            int nx=cx+dx[d]; int ny=cy+dy[d];
            if(nx<0||nx>=MAP_W||ny<0||ny>=MAP_H)continue;
            if(grid[ny][nx]==1)continue;
            int nid=pos2id(nx,ny);
            if(ctx.dist[minId]!=INF && ctx.dist[nid]>ctx.dist[minId]+1){
                ctx.dist[nid]=ctx.dist[minId]+1;
                ctx.prev[nid]=minId;
            }
        }
    }
}

void printPath(DijkstraCtx &ctx,int tx,int ty){
    int tid = pos2id(tx,ty);
    if(ctx.dist[tid]==INF){cout<<"Target unreachable"<<endl;return;}
    cout<<"Path(reversed): ";
    int cur=tid;
    while(cur!=-1){
        int x,y; id2pos(cur,x,y);
        cout<<"("<<x<<","<<y<<") ";
        cur=ctx.prev[cur];
    }
    cout<<endl;
}

bool loadMap(const char* filename){
    ifstream fin(filename);
    if(!fin){cout<<"Cannot open "<<filename<<endl;return false;}
    for(int y=0;y<MAP_H;y++)
        for(int x=0;x<MAP_W;x++)
            fin>>grid[y][x];
    fin.close();
    cout<<"Loaded map "<<MAP_W<<"x"<<MAP_H<<endl;
    return true;
}

void testDijkstra(const char* mapfile,int sx,int sy,int tx,int ty){
    if(!loadMap(mapfile)) return;
    DijkstraCtx ctx;
    dijkstra(ctx,sx,sy);
    printPath(ctx,tx,ty);
}

//=====8 激光点云排序=====
struct LidarPoint{
    float angle;
    float distance;
};

void quickSortLidar(LidarPoint arr[],int l,int r){
    if(l>=r) return;
    int i=l,j=r;
    LidarPoint pivot = arr[(l+r)/2];
    while(i<=j){
        while(arr[i].distance < pivot.distance)i++;
        while(arr[j].distance > pivot.distance)j--;
        if(i<=j){
            swap(arr[i],arr[j]);
            i++;j--;
        }
    }
    quickSortLidar(arr,l,j);
    quickSortLidar(arr,i,r);
}

void printPoints(LidarPoint pts[],int n){
    for(int i=0;i<n;i++){
        cout<<"angle:"<<pts[i].angle<<"°, dist:"<<pts[i].distance<<"m | ";
    }
    cout<<endl;
}

#define MAX_POINT 200
int testLidarCsv(const char* filename){
    ifstream fin(filename);
    if(!fin){
        cout<<"Cannot open "<<filename<<endl;
        return 0;
    }
    LidarPoint buf[MAX_POINT];
    string line;
    getline(fin, line);
    int cnt = 0;
    while (cnt < MAX_POINT && getline(fin, line)){
        stringstream ss(line);
        float a, d;
        char comma;
        if(ss >> a >> comma >> d){
            buf[cnt].angle = a;
            buf[cnt].distance = d;
            cnt++;
        }
    }
    fin.close();
    cout<<"Total lidar points:"<<cnt<<endl;
    cout<<"Before sort:"<<endl;
    printPoints(buf,cnt);
    quickSortLidar(buf,0,cnt-1);
    cout<<"After sort by distance:"<<endl;
    printPoints(buf,cnt);
    return cnt;
}

//====主函数====
int main(){
    cout<<"========2 Stack test(action.txt)========"<<endl;
    testStackFile("action.txt");

    cout<<"\n========4 Serial test(serial.txt)========"<<endl;
    testSerialFile("serial.txt");

    cout<<"\n========6 Dijkstra(map.txt) start(0,0) end(9,9)========"<<endl;
    testDijkstra("map.txt",0,0,9,9);

    cout<<"\n========8 Lidar sort(lidar.csv)========"<<endl;
    testLidarCsv("lidar.csv");

    system("pause");
    return 0;
}

